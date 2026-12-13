// SPDX-License-Identifier: GPL-3.0-only
#include "aot/artifact.hpp"
#include "aot/code.hpp"
#include "calls.hpp"
#include "files/directory.hpp"
#include "files/read.hpp"
#include "fixture.hpp"
#include "io/peer_port.hpp"

#include "llvm-c/BitReader.h"
#include "llvm-c/BitWriter.h"
#include "llvm-c/Core.h"
#include "llvm-c/Types.h"
#include "llvm/BinaryFormat/Dwarf.h"
#include "llvm/IR/DIBuilder.h"
#include "llvm/IR/DebugInfoMetadata.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/Instruction.h"
#include "llvm/IR/Metadata.h"
#include "llvm/IR/Module.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <future>
#include <iostream>
#include <memory>
#include <span>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <vector>

namespace {
using namespace blofeld::host::aot;
using blofeld::test::aot::calls;
std::atomic<unsigned> started{0}, finished{0};
std::array<std::atomic<unsigned>, 2> native_started{}, native_finished{};
constexpr std::string_view function_abi = "llvm19;cc=0;type=i32 (i32, ptr)";
constexpr std::string_view getter_abi = "llvm19;cc=0;type=i32 ()";
constexpr const char *snapshot = "_Z12aot_snapshotPKj";

template <auto Dispose> struct Delete {
  void operator()(auto *value) const noexcept { Dispose(value); }
};
template <class Ref, auto Dispose>
using Owner = std::unique_ptr<std::remove_pointer_t<Ref>, Delete<Dispose>>;

void require(const bool passed, const char *message) {
  if (!passed) { throw std::runtime_error(message); }
}

std::vector<std::byte> copy(LLVMMemoryBufferRef buffer) {
  const auto *first = reinterpret_cast<const std::byte *>(LLVMGetBufferStart(buffer));
  return {first, first + LLVMGetBufferSize(buffer)};
}

std::vector<std::byte> read(const char *path) {
  LLVMMemoryBufferRef raw = nullptr;
  char *raw_error = nullptr;
  const auto failed = LLVMCreateMemoryBufferWithContentsOfFile(path, &raw, &raw_error);
  const Owner<LLVMMemoryBufferRef, LLVMDisposeMemoryBuffer> input(raw);
  const Owner<char *, LLVMDisposeMessage> error(raw_error);
  require(failed == 0 && input != nullptr, "Read independently Clang-compiled component IR");
  return copy(input.get());
}

template <class Action>
std::vector<std::byte> change(const std::vector<std::byte> &bytes, Action action) {
  const Owner<LLVMContextRef, LLVMContextDispose> context(LLVMContextCreate());
  const Owner<LLVMMemoryBufferRef, LLVMDisposeMemoryBuffer> input(
      LLVMCreateMemoryBufferWithMemoryRangeCopy(
          reinterpret_cast<const char *>(bytes.data()), bytes.size(), "contract"));
  LLVMModuleRef raw = nullptr;
  require(LLVMParseBitcodeInContext2(context.get(), input.get(), &raw) == 0,
          "Parse a valid independently compiled contract fixture");
  const Owner<LLVMModuleRef, LLVMDisposeModule> module(raw);
  action(module.get());
  const Owner<LLVMMemoryBufferRef, LLVMDisposeMemoryBuffer> output(
      LLVMWriteBitcodeToMemoryBuffer(module.get()));
  return copy(output.get());
}

struct Inputs {
  std::vector<std::byte> first = read(BLOFELD_AOT_FIRST), second = read(BLOFELD_AOT_SECOND),
                         host = read(BLOFELD_AOT_HOST);
  std::array<std::string, 3> names{"aot_first", "aot_second", "aot_initializations"};
  std::array<Export, 3> exports{{{.name = names[0], .abi = function_abi},
                                 {.name = names[1], .abi = function_abi},
                                 {.name = names[2], .abi = getter_abi}}};

  [[nodiscard]] std::array<Module, 3> modules() const {
    return {{{.bitcode = first, .exports = std::span(exports).subspan(0, 1)},
             {.bitcode = second, .exports = std::span(exports).subspan(1, 1)},
             {.bitcode = host, .exports = std::span(exports).subspan(2, 1)}}};
  }
};

void source_intervals() {
  constexpr std::uint64_t high_variant = (std::uint64_t{1} << 48) + 7;
  Inputs inputs;
  inputs.first = change(inputs.first, [](LLVMModuleRef module) {
    auto &native = *llvm::unwrap(module);
    llvm::DIBuilder debug(native);
    auto *file = debug.createFile("core-variant-" + std::to_string(high_variant) + ".S", "");
    debug.createCompileUnit(llvm::dwarf::DW_LANG_Mips_Assembler,
                            file,
                            "authored source-map fixture",
                            true,
                            "",
                            0,
                            "",
                            llvm::DICompileUnit::LineTablesOnly);
    native.addModuleFlag(llvm::Module::Warning, "Debug Info Version", llvm::DEBUG_METADATA_VERSION);
    native.addModuleFlag(llvm::Module::Warning, "Dwarf Version", 4);
    auto *function = native.getFunction("aot_first");
    require(function != nullptr, "The authored fixture supplies its actual source function");
    auto *scope = debug.createFunction(file,
                                       function->getName(),
                                       function->getName(),
                                       file,
                                       0,
                                       debug.createSubroutineType(debug.getOrCreateTypeArray({})),
                                       0,
                                       llvm::DINode::FlagZero,
                                       llvm::DISubprogram::SPFlagDefinition);
    function->setSubprogram(scope);
    for (auto &block : *function) {
      for (auto &instruction : block) {
        instruction.setDebugLoc(llvm::DILocation::get(native.getContext(), 1, 0, scope));
      }
    }
    debug.finalize();
  });
  const auto root = std::filesystem::path(BLOFELD_AOT_CACHE_TEST) / "source-map";
  std::filesystem::remove_all(root);
  for (const bool cached : {false, true}) {
    const auto before = calls().optimizations;
    const Code code(inputs.modules(), {}, root);
    const auto map = code.fault_map();
    require(!map.text_ranges.empty() && !map.sites.empty(),
            "The provider publishes actual linked executable blocks and parsed line intervals");
    const auto entry = reinterpret_cast<std::uintptr_t>(code.address("aot_first"));
    const auto covered = [&](const std::uintptr_t address, const std::uint64_t size) {
      return std::ranges::any_of(map.text_ranges, [&](const auto &range) {
        return address >= range.address && address - range.address < range.size &&
               size <= range.size - (address - range.address);
      });
    };
    require(covered(entry, 1), "The exported entry belongs to an actual executable block");
    for (const auto &site : map.sites) {
      require(site.variant == high_variant && site.guest_pc == 0 && site.size != 0 &&
                  covered(site.address, site.size),
              "Every linked source interval retains PC0 and the complete 64-bit variant");
    }
    for (std::size_t index = 1; index < map.text_ranges.size(); ++index) {
      const auto &previous = map.text_ranges[index - 1];
      require(previous.address + previous.size <= map.text_ranges[index].address,
              "Executable ranges are sorted and disjoint after relocation");
    }
    for (std::size_t index = 1; index < map.sites.size(); ++index) {
      const auto &previous = map.sites[index - 1];
      require(previous.address + previous.size <= map.sites[index].address,
              "Source intervals are sorted and disjoint after relocation");
    }
    if (cached) {
      require(calls().optimizations == before,
              "A cached object reconstructs source intervals without reoptimizing");
    }
  }
}

template <unsigned Instance> unsigned native_step(const unsigned value, unsigned *state) noexcept {
  *state = (*state * 3) ^ value;
  return *state + 7 + Instance;
}

template <unsigned Instance> void native_event(const unsigned event) noexcept {
  if (event == 1) {
    ++native_started[Instance];
  } else if (event == 2) {
    ++native_finished[Instance];
  } else {
    std::terminate();
  }
}

struct Channel {
  blofeld::vi::PeerPort &peer;
  std::stop_token stop;
};

unsigned native_send(void *owner, const unsigned value, const std::uint64_t ticks) noexcept {
  auto &channel = *static_cast<Channel *>(owner);
  constexpr unsigned byte_mask = 0xff;
  return value <= byte_mask && channel.peer.mcu_data({.mask = byte_mask,
                                                      .known = byte_mask,
                                                      .value = static_cast<std::uint8_t>(value)},
                                                     ticks,
                                                     channel.stop)
             ? 1U
             : 0U;
}

struct ImportInputs {
  std::vector<std::byte> bytes = read(BLOFELD_AOT_IMPORTS);
  std::array<Export, 2> exports{
      {{.name = "aot_import_step", .abi = function_abi},
       {.name = "aot_import_send", .abi = "llvm19;cc=0;type=i32 (ptr, i32, i64)"}}};
  std::array<Import, 3> imports{{{.name = "aot_native_step",
                                  .abi = function_abi,
                                  .address = std::bit_cast<const void *>(&native_step<0>)},
                                 {.name = "aot_native_event",
                                  .abi = "llvm19;cc=0;type=void (i32)",
                                  .address = std::bit_cast<const void *>(&native_event<0>)},
                                 {.name = "aot_native_send",
                                  .abi = "llvm19;cc=0;type=i32 (ptr, i32, i64)",
                                  .address = std::bit_cast<const void *>(&native_send)}}};

  [[nodiscard]] std::array<Module, 1> modules() const {
    return {{{.bitcode = bytes, .exports = exports}}};
  }
};

template <unsigned Instance> std::shared_ptr<const Code> imported_code() {
  ImportInputs inputs;
  inputs.imports[0].address = std::bit_cast<const void *>(&native_step<Instance>);
  inputs.imports[1].address = std::bit_cast<const void *>(&native_event<Instance>);
  return std::make_shared<const Code>(inputs.modules(), inputs.imports);
}

std::vector<std::filesystem::path> cache_files(const std::filesystem::path &root) {
  std::vector<std::filesystem::path> files;
  for (const auto &entry : std::filesystem::directory_iterator(root)) {
    const auto suffix = entry.path().extension();
    require(suffix == ".o", "A native cache contains only relocatable objects");
    files.push_back(entry.path());
  }
  return files;
}

template <unsigned Instance>
void cached_imports(
    const std::filesystem::path &root,
    const Code::ExecutableMemory memory = Code::ExecutableMemory::standard,
    const blofeld::host::aot::Preparation preparation = blofeld::host::aot::Preparation::allow) {
  ImportInputs inputs;
  inputs.imports[0].address = std::bit_cast<const void *>(&native_step<Instance>);
  inputs.imports[1].address = std::bit_cast<const void *>(&native_event<Instance>);
  const auto begun = native_started[Instance].load();
  const auto ended = native_finished[Instance].load();
  {
    const Code code(inputs.modules(), inputs.imports, root, memory, preparation);
    require(native_started[Instance].load() == begun + 1 &&
                native_finished[Instance].load() == ended,
            "Cached code initializes against its current imports before publication");
    using Step = unsigned (*)(unsigned, unsigned *) noexcept;
    auto state = 5U;
    const auto result = std::bit_cast<Step>(code.address("aot_import_step"))(11, &state);
    require(result == (Instance == 0 ? 14U : 8U) && state == (Instance == 0 ? 7U : 0U),
            "Each cached instance resolves fresh import addresses and owns fresh mutable state");
  }
  require(native_finished[Instance].load() == ended + 1,
          "Cached code retains actual native destructor registration and teardown");
}

void cached_globals(const std::filesystem::path &root) {
  const Inputs input;
  const auto begun = started.load();
  const auto ended = finished.load();
  unsigned cold_passes = 0;
  for (unsigned instance = 0; instance < 2; ++instance) {
    const Code code(input.modules(), {}, root);
    using Getter = unsigned (*)() noexcept;
    require(std::bit_cast<Getter>(code.address("aot_initializations"))() == 1 &&
                started.load() == begun + instance + 1 && finished.load() == ended + instance,
            "Each cached native instance initializes its own original mutable globals once");
    if (instance == 0) { cold_passes = calls().optimizations; }
    require(calls().optimizations == cold_passes,
            "The warm native-global instance reuses validated O3 without another optimizer call");
  }
  require(finished.load() == ended + 2, "Each cached native-global instance finalizes once");
}

void damaged_artifacts(const std::filesystem::path &path) {
  const auto root = path.parent_path();
  constexpr std::size_t limit = std::size_t{1} << 24U;
  const auto original = blofeld::host::read_file(path, limit);
  for (const unsigned failure : {0U, 1U, 2U}) {
    auto corrupt = original;
    if (failure == 2) {
      corrupt.resize(8);
    } else {
      const auto index = failure == 0 ? 0 : corrupt.size() - 1;
      corrupt[index] ^= 1;
    }
    {
      const blofeld::host::Directory directory(root);
      directory.replace(path.filename().string(), corrupt);
    }
    const auto passes = calls().optimizations;
    bool refused = false;
    try {
      cached_imports<0>(
          root, Code::ExecutableMemory::standard, blofeld::host::aot::Preparation::load_only);
    } catch (const std::runtime_error &) { refused = true; }
    require(refused && calls().optimizations == passes,
            "A regular start refuses corrupt artifacts without entering LLVM optimization");
    cached_imports<0>(root);
    require(blofeld::host::read_file(path, limit) == original && calls().optimizations > passes,
            "Preparation rebuilds exactly the same native object after cache damage");
  }
}

void cached_code() {
  const std::filesystem::path root(BLOFELD_AOT_CACHE_TEST);
  std::filesystem::remove_all(root);
  const auto before = calls().optimizations;
  cached_imports<0>(root);
  const auto optimized = calls().optimizations;
  require(optimized > before, "A cold artifact is produced by the actual LLVM optimizer");
  const auto files = cache_files(root);
  require(files.size() == 1, "Explicit preparation publishes one relocatable object");
  constexpr std::size_t limit = std::size_t{1} << 24U;
  const auto object = blofeld::host::read_file(files.front(), limit);
  const auto modified = std::filesystem::last_write_time(files.front());
  const auto added_ir = calls().modules;
  cached_imports<1>(
      root, Code::ExecutableMemory::standard, blofeld::host::aot::Preparation::load_only);
#if defined(__APPLE__) && defined(__aarch64__)
  cached_imports<1>(root, Code::ExecutableMemory::jit, blofeld::host::aot::Preparation::load_only);
#endif
  require(cache_files(root).size() == 1 &&
              blofeld::host::read_file(files.front(), limit) == object &&
              std::filesystem::last_write_time(files.front()) == modified &&
              calls().optimizations == optimized && calls().modules == added_ir,
          "A warm instance relinks the object without submitting IR or rewriting the cache");
  damaged_artifacts(files.front());
  const ImportInputs input;
  const auto begun = native_started[0].load();
  auto invalid = input;
  invalid.imports[0].abi = "wrong";
  bool refused = false;
  try {
    const Code code(invalid.modules(), invalid.imports, root);
  } catch (const std::invalid_argument &) { refused = true; }
  require(refused && native_started[0].load() == begun && cache_files(root).size() == 1,
          "A valid warm cache cannot bypass current input ABI validation");
  constexpr unsigned changed_result = 42;
  invalid = input;
  invalid.bytes = change(input.bytes, [](LLVMModuleRef module) {
    auto *function = LLVMGetNamedFunction(module, "aot_import_step");
    auto *returned = LLVMGetBasicBlockTerminator(LLVMGetEntryBasicBlock(function));
    require(LLVMGetInstructionOpcode(returned) == LLVMRet, "Change an actual native return");
    LLVMSetOperand(
        returned,
        0,
        LLVMConstInt(LLVMInt32TypeInContext(LLVMGetModuleContext(module)), changed_result, 0));
  });
  {
    const Code code(invalid.modules(), invalid.imports, root);
    using Step = unsigned (*)(unsigned, unsigned *) noexcept;
    auto state = 5U;
    require(std::bit_cast<Step>(code.address("aot_import_step"))(11, &state) == changed_result &&
                state == 7 && cache_files(root).size() == 2,
            "Changed source semantics require a different native object");
  }
  cached_imports<0>(root);
  require(cache_files(root).size() == 2, "Distinct immutable source artifacts coexist");
  cached_globals(root / "globals");
  std::filesystem::remove_all(root);
}

void native_imports() {
  const auto first_start = native_started[0].load();
  const auto second_start = native_started[1].load();
  const auto first_end = native_finished[0].load();
  const auto second_end = native_finished[1].load();
  auto first = imported_code<0>();
  auto second = imported_code<1>();
  require(native_started[0].load() == first_start + 1 &&
              native_started[1].load() == second_start + 1 &&
              native_finished[0].load() == first_end && native_finished[1].load() == second_end,
          "Each module's actual constructor resolves its private native import before publication");
  using Step = unsigned (*)(unsigned, unsigned *) noexcept;
  auto first_state = 5U;
  auto second_state = 5U;
  require(
      std::bit_cast<Step>(first->address("aot_import_step"))(11, &first_state) == 14 &&
          first_state == 7 &&
          std::bit_cast<Step>(second->address("aot_import_step"))(11, &second_state) == 8 &&
          second_state == 0,
      "The same import names preserve ordered pointer writes through different native providers");
  bool rejected = false;
  try {
    static_cast<void>(first->address("aot_native_step"));
  } catch (const std::invalid_argument &) { rejected = true; }
  require(rejected, "An imported implementation is not a declared instrument export");
  auto retained = first;
  first.reset();
  second.reset();
  require(native_finished[0].load() == first_end && native_finished[1].load() == second_end + 1 &&
              retained->native_bytes() != 0,
          "Independent code owners retain their own imports and finalize only their own module");
  retained.reset();
  require(
      native_finished[0].load() == first_end + 1 && native_finished[1].load() == second_end + 1,
      "The last binding finalizes through its own import after the other owner has disappeared");
}

void imported_channel() {
  const auto code = imported_code<0>();
  using Send = unsigned (*)(void *, unsigned, std::uint64_t) noexcept;
  const auto send = std::bit_cast<Send>(code->address("aot_import_send"));
  blofeld::vi::PeerPort peer;
#if defined(_LIBCPP_VERSION)
  std::stop_source stop;
#else
  const std::stop_source stop;
#endif
  Channel channel{.peer = peer, .stop = stop.get_token()};
  constexpr unsigned capacity = 256;
  for (unsigned index = 0; index < capacity; ++index) {
    require(send(&channel, index, index) == 1,
            "Fused native execution publishes actual data through the original channel provider");
  }
  std::promise<unsigned> promise;
  auto completed = promise.get_future();
  std::jthread producer([&] { promise.set_value(send(&channel, 0, capacity)); });
  const auto blocked = completed.wait_for(std::chrono::milliseconds{16});
  const auto first = peer.sample_mcu_data(0);
  const auto ready = completed.wait_for(std::chrono::seconds{2});
  stop.request_stop();
  producer.join();
  require(
      blocked == std::future_status::timeout && ready == std::future_status::ready &&
          completed.get() == 1 && first.value == 0 &&
          peer.sample_mcu_data(capacity - 1).value == capacity - 1 &&
          peer.sample_mcu_data(capacity).value == 0 && peer.error() == nullptr,
      "The native receiver wakes a full-queue imported producer through the same wait provider");
  require(send(&channel, 1, capacity + 1) == 0 && peer.mcu_data().value == 0,
          "A stopped actual native import cannot fabricate successful channel publication");
}

std::shared_ptr<const Code> prepare(const bool reverse) {
  const Inputs inputs;
  auto modules = inputs.modules();
  if (reverse) { std::ranges::reverse(modules); }
  return std::make_shared<const Code>(modules);
}

unsigned first_reference(const unsigned value, unsigned &state) {
  const auto mixed = (state * 3) ^ value;
  state = mixed + value;
  return (mixed + 7) ^ state;
}

unsigned second_reference(const unsigned value, unsigned &state) {
  const auto first = first_reference(value, state);
  state = (state * 3) ^ first;
  return first + state + 7;
}

using Function = unsigned (*)(unsigned, unsigned *) noexcept;

struct Binding {
  std::shared_ptr<const Code> owner;
  Function function = nullptr;
};

void verify(const Binding &binding, unsigned (*reference)(unsigned, unsigned &)) {
  constexpr unsigned byte_values = 256;
  constexpr std::array seeds{0U, 1U, 17U, 8192U};
  for (const auto seed : seeds) {
    for (unsigned value = 0; value < byte_values; ++value) {
      auto expected = seed;
      auto actual = seed;
      const auto result = reference(value, expected);
      require(binding.function(value, &actual) == result && actual == expected,
              "Joint native execution preserves independent arithmetic and ordered effects");
    }
  }
}

void lifetime(const bool reverse) {
  const auto before = calls();
  const auto initializations = started.load();
  const auto finalizations = finished.load();
  auto owner = prepare(reverse);
  const auto prepared = calls();
  require(prepared.machines == before.machines + 1 && prepared.engines == before.engines + 1 &&
              prepared.objects == before.objects + 1 && prepared.modules == before.modules + 1 &&
              prepared.helpers == before.helpers && owner->native_bytes() != 0,
          "All components receive one final native optimizer/object/owner with host calls fused");
  using Getter = unsigned (*)() noexcept;
  require(std::bit_cast<Getter>(owner->address("aot_initializations"))() == 1 &&
              started.load() == initializations + 1 && finished.load() == finalizations,
          "The actual native module initializer runs exactly once");
  const std::weak_ptr<const Code> weak = owner;
  Binding first{.owner = owner, .function = std::bit_cast<Function>(owner->address("aot_first"))};
  Binding second{.owner = owner, .function = std::bit_cast<Function>(owner->address("aot_second"))};
  bool rejected = false;
  try {
    static_cast<void>(owner->address("aot_host"));
  } catch (const std::invalid_argument &) { rejected = true; }
  require(rejected, "Only declared roots are public native exports");
  owner.reset();
  verify(first, first_reference);
  verify(second, second_reference);
  first = {};
  require(!weak.expired() && finished.load() == finalizations,
          "Either component binding retains the same code resource");
  verify(second, second_reference);
  require(calls() == prepared, "Native execution never reenters the compiler");
  second = {};
  require(weak.expired() && finished.load() == finalizations + 1,
          "The actual native module finalizer runs once after the last binding expires");
}

void return_contract() {
  Inputs inputs;
  inputs.first = change(inputs.first, [](LLVMModuleRef module) {
    auto *function = LLVMGetNamedFunction(module, "aot_first");
    for (auto *block = LLVMGetFirstBasicBlock(function); block != nullptr;
         block = LLVMGetNextBasicBlock(block)) {
      for (auto *instruction = LLVMGetFirstInstruction(block); instruction != nullptr;
           instruction = LLVMGetNextInstruction(instruction)) {
        if (LLVMIsACallInst(instruction) != nullptr &&
            LLVMGetCalledValue(instruction) == LLVMGetNamedFunction(module, "aot_host")) {
          constexpr std::string_view name = "noundef";
          LLVMAddCallSiteAttribute(
              instruction,
              LLVMAttributeReturnIndex,
              LLVMCreateEnumAttribute(LLVMGetModuleContext(module),
                                      LLVMGetEnumAttributeKindForName(name.data(), name.size()),
                                      0));
        }
      }
    }
  });
  const auto modules = inputs.modules();
  const auto owner = std::make_shared<const Code>(modules);
  verify({.owner = owner, .function = std::bit_cast<Function>(owner->address("aot_first"))},
         first_reference);
}

void import_process_isolation() {
  const auto initializations = started.load();
  const auto finalizations = finished.load();
  const auto private_start = native_started[1].load();
  const auto private_end = native_finished[1].load();
  {
    const Inputs inputs;
    const std::array imports{Import{.name = "aot_test_event",
                                    .abi = "llvm19;cc=0;type=void (i32)",
                                    .address = std::bit_cast<const void *>(&native_event<1>)}};
    const Code owner(inputs.modules(), imports);
    require(native_started[1].load() == private_start + 1 && started.load() == initializations,
            "An explicit owner-local import takes precedence over an existing process symbol");
  }
  require(native_finished[1].load() == private_end + 1 && finished.load() == finalizations,
          "The actual module finalizer uses its owner-local implementation");
  {
    const auto owner = prepare(false);
    require(started.load() == initializations + 1 &&
                native_started[1].load() == private_start + 1 && owner->native_bytes() != 0,
            "A later unbound module still resolves the original process function");
  }
  require(finished.load() == finalizations + 1 && native_finished[1].load() == private_end + 1,
          "Explicit native bindings never replace process-wide symbol resolution");
}

void rejected(const std::span<const Module> modules, const std::string_view reason) {
  const auto before = calls();
  const auto initializations = started.load();
  bool failed = false;
  try {
    const Code code(modules);
  } catch (const std::invalid_argument &error) {
    failed = std::string_view(error.what()).contains(reason);
  }
  require(failed && calls() == before && started.load() == initializations,
          "An invalid original contract fails before native machinery or initialization");
}

void attribute(LLVMValueRef function,
               const unsigned index,
               const std::string_view name,
               const std::uint64_t value = 0) {
  const auto kind = LLVMGetEnumAttributeKindForName(name.data(), name.size());
  require(kind != 0, "The contract attribute exists in packaged LLVM19");
  LLVMAddAttributeAtIndex(
      function,
      index,
      LLVMCreateEnumAttribute(LLVMGetModuleContext(LLVMGetGlobalParent(function)), kind, value));
}

void rejected_imports(const std::span<const Module> modules,
                      const std::span<const Import> imports,
                      const std::string_view reason) {
  const auto before = calls();
  const auto initializations = native_started[0].load();
  bool failed = false;
  try {
    const Code code(modules, imports);
  } catch (const std::invalid_argument &error) {
    failed = std::string_view(error.what()).contains(reason);
  }
  require(failed && calls() == before && native_started[0].load() == initializations,
          "An invalid native import fails before compilation, materialization or module startup");
}

void import_contracts() {
  ImportInputs inputs;
  const auto modules = inputs.modules();
  rejected_imports(modules, {}, "unresolved native symbol");
  constexpr std::string_view bad_name{"bad\0name", 8};
  const std::array invalid{
      Import{.name = "", .abi = function_abi, .address = inputs.imports[0].address},
      Import{.name = bad_name, .abi = function_abi, .address = inputs.imports[0].address},
      Import{.name = "__cxa_atexit", .abi = function_abi, .address = inputs.imports[0].address},
      Import{.name = "llvm.fake", .abi = function_abi, .address = inputs.imports[0].address},
      Import{.name = "aot_native_step", .abi = "", .address = inputs.imports[0].address},
      Import{.name = "aot_native_step", .abi = function_abi, .address = nullptr},
      Import{.name = "aot_native_step", .abi = getter_abi, .address = inputs.imports[0].address},
      Import{
          .name = "absent_native_step", .abi = function_abi, .address = inputs.imports[0].address},
      Import{.name = "aot_import_step", .abi = function_abi, .address = inputs.imports[0].address}};
  for (const auto entry : invalid) {
    auto bindings = inputs.imports;
    bindings[0] = entry;
    rejected_imports(modules, bindings, "native import");
  }
  const std::array duplicate{
      inputs.imports[0], inputs.imports[1], inputs.imports[2], inputs.imports[0]};
  rejected_imports(modules, duplicate, "duplicate native import");
  inputs.bytes = change(inputs.bytes, [](LLVMModuleRef module) {
    LLVMAddGlobal(module, LLVMInt32TypeInContext(LLVMGetModuleContext(module)), "aot_data");
  });
  inputs.imports[0].name = "aot_data";
  rejected_imports(inputs.modules(), inputs.imports, "not a function");
}

void import_call_contracts() {
  ImportInputs inputs;
  inputs.bytes = change(inputs.bytes, [](LLVMModuleRef module) {
    auto *function = LLVMGetNamedFunction(module, "aot_native_step");
    bool changed = false;
    for (auto *block = LLVMGetFirstBasicBlock(LLVMGetNamedFunction(module, "aot_import_step"));
         block != nullptr;
         block = LLVMGetNextBasicBlock(block)) {
      for (auto *instruction = LLVMGetFirstInstruction(block); instruction != nullptr;
           instruction = LLVMGetNextInstruction(instruction)) {
        if (LLVMIsACallInst(instruction) != nullptr &&
            LLVMGetCalledValue(instruction) == function) {
          constexpr std::string_view name = "zeroext";
          LLVMAddCallSiteAttribute(
              instruction,
              LLVMAttributeReturnIndex,
              LLVMCreateEnumAttribute(LLVMGetModuleContext(module),
                                      LLVMGetEnumAttributeKindForName(name.data(), name.size()),
                                      0));
          changed = true;
        }
      }
    }
    require(changed, "Mutate an actual native import invocation's ABI attribute");
  });
  rejected_imports(inputs.modules(), inputs.imports, "ABI attribute mismatch");
}

void import_module_contracts() {
  const ImportInputs inputs;
  const auto other = change(read(BLOFELD_AOT_FIRST), [](LLVMModuleRef module) {
    auto *function = LLVMGetNamedFunction(module, "aot_host");
    constexpr std::string_view name = "aot_native_step";
    LLVMSetValueName2(function, name.data(), name.size());
    LLVMSetFunctionCallConv(function, LLVMFastCallConv);
    for (auto *block = LLVMGetFirstBasicBlock(LLVMGetNamedFunction(module, "aot_first"));
         block != nullptr;
         block = LLVMGetNextBasicBlock(block)) {
      for (auto *instruction = LLVMGetFirstInstruction(block); instruction != nullptr;
           instruction = LLVMGetNextInstruction(instruction)) {
        if (LLVMIsACallInst(instruction) != nullptr &&
            LLVMGetCalledValue(instruction) == function) {
          LLVMSetInstructionCallConv(instruction, LLVMFastCallConv);
        }
      }
    }
  });
  constexpr std::array exports{Export{.name = "aot_first", .abi = function_abi}};
  std::array modules{inputs.modules()[0], Module{.bitcode = other, .exports = exports}};
  rejected_imports(modules, inputs.imports, "incompatible ABI");
  std::ranges::reverse(modules);
  rejected_imports(modules, inputs.imports, "incompatible ABI");
}

void contracts() {
  Inputs inputs;
  rejected({}, "requires declared");
  auto modules = inputs.modules();
  rejected(std::span(modules).first(2), "aot_host");
  modules[2].bitcode = {};
  rejected(modules, "bitcode is empty");
  modules = inputs.modules();
  const std::array invalid{std::byte{0}, std::byte{1}};
  modules[2].bitcode = invalid;
  rejected(modules, "bitcode");
  modules = inputs.modules();
  inputs.exports[0].abi = getter_abi;
  rejected(modules, "incompatible ABI");
  inputs.exports[0].abi = function_abi;
  inputs.exports[0].name = "absent_export";
  rejected(modules, "missing");
  inputs.exports[0].name = inputs.names[0];
  modules[1].exports = modules[0].exports;
  rejected(modules, "duplicate export");
  const auto original = inputs.host;
  const auto malformed = [&](auto mutation, const std::string_view reason) {
    inputs.host = change(original, mutation);
    const auto changed = inputs.modules();
    rejected(changed, reason);
    auto reversed = changed;
    std::ranges::reverse(reversed);
    rejected(reversed, reason);
  };
  malformed([](LLVMModuleRef module) { LLVMSetTarget(module, "wasm32-unknown-unknown"); },
            "target");
  malformed([](LLVMModuleRef module) { LLVMSetDataLayout(module, "e-p:32:32"); }, "data layouts");
  malformed(
      [](LLVMModuleRef module) {
        LLVMSetFunctionCallConv(LLVMGetNamedFunction(module, "aot_host"), LLVMFastCallConv);
      },
      "ABI mismatch");
  malformed(
      [](LLVMModuleRef module) {
        attribute(LLVMGetNamedFunction(module, "aot_host"), 2, "noalias");
      },
      "parameter contract");
  malformed(
      [](LLVMModuleRef module) {
        attribute(LLVMGetNamedFunction(module, "aot_host"), 2, "align", 16);
      },
      "pointer guarantee");
  malformed(
      [](LLVMModuleRef module) {
        attribute(LLVMGetNamedFunction(module, "aot_host"), 2, "dereferenceable", 64);
      },
      "pointer guarantee");
  malformed(
      [](LLVMModuleRef module) {
        constexpr std::string_view name = "nounwind";
        LLVMRemoveEnumAttributeAtIndex(LLVMGetNamedFunction(module, "aot_host"),
                                       static_cast<LLVMAttributeIndex>(LLVMAttributeFunctionIndex),
                                       LLVMGetEnumAttributeKindForName(name.data(), name.size()));
      },
      "function guarantee");
  malformed(
      [](LLVMModuleRef module) {
        constexpr std::string_view key = "target-features";
        constexpr std::string_view value = "+blofeld_unknown_feature";
        LLVMAddAttributeAtIndex(
            LLVMGetNamedFunction(module, "aot_host"),
            static_cast<LLVMAttributeIndex>(LLVMAttributeFunctionIndex),
            LLVMCreateStringAttribute(
                LLVMGetModuleContext(module), key.data(), key.size(), value.data(), value.size()));
      },
      "unknown target feature");
  const auto add_pointer = [](LLVMModuleRef module, LLVMValueRef address) {
    auto *pointer = LLVMPointerTypeInContext(LLVMGetModuleContext(module), 0);
    auto *global = LLVMAddGlobal(module, pointer, "absolute_pointer");
    LLVMSetInitializer(global, LLVMConstIntToPtr(address, pointer));
  };
  const auto with_address = [&](const std::uint64_t address) {
    return [&, address](LLVMModuleRef module) {
      add_pointer(module,
                  LLVMConstInt(LLVMInt64TypeInContext(LLVMGetModuleContext(module)), address, 0));
    };
  };
  malformed(with_address(4096), "absolute host pointer");
  malformed(
      [&](LLVMModuleRef module) {
        constexpr std::array<std::uint64_t, 2> words{16, 1};
        auto *type = LLVMIntTypeInContext(LLVMGetModuleContext(module), 128);
        add_pointer(module, LLVMConstIntOfArbitraryPrecision(type, words.size(), words.data()));
      },
      "absolute host pointer");
#if defined(__APPLE__)
  inputs.host = change(original, with_address(16));
  const Code sentinel(inputs.modules());
#else
  malformed(with_address(16), "absolute host pointer");
#endif
}

void aggregate_contracts() {
  struct Shape {
    unsigned elements, bits;
    bool packed;
  };

  Inputs inputs;
  const auto original = inputs.second;
  constexpr std::array shapes{Shape{.elements = 7, .bits = 32, .packed = false},
                              Shape{.elements = 9, .bits = 32, .packed = false},
                              Shape{.elements = 4, .bits = 64, .packed = false},
                              Shape{.elements = 8, .bits = 32, .packed = true}};
  for (const auto shape : shapes) {
    inputs.second = change(original, [shape](LLVMModuleRef module) {
      auto *context = LLVMGetModuleContext(module);
      auto *function = LLVMGetNamedFunction(module, snapshot);
      require(function != nullptr, "The independent fixture defines its aggregate return");
      auto *array = LLVMArrayType(LLVMIntTypeInContext(context, shape.bits), shape.elements);
      auto *storage = LLVMStructTypeInContext(context, &array, 1, 0);
      auto *type = LLVMStructTypeInContext(context, &storage, 1, shape.packed ? 1 : 0);
      constexpr std::string_view name = "sret";
      LLVMAddAttributeAtIndex(
          function,
          1,
          LLVMCreateTypeAttribute(
              context, LLVMGetEnumAttributeKindForName(name.data(), name.size()), type));
    });
    auto modules = inputs.modules();
    rejected(modules, "ABI attribute mismatch");
    std::ranges::reverse(modules);
    rejected(modules, "ABI attribute mismatch");
  }
  inputs.second = original;
  const auto host = inputs.host;
  for (const bool escape : {false, true}) {
    inputs.host = change(host, [&](LLVMModuleRef module) {
      auto *function = LLVMGetNamedFunction(module, "aot_host");
      bool changed = false;
      for (auto *block = LLVMGetFirstBasicBlock(function); block != nullptr;
           block = LLVMGetNextBasicBlock(block)) {
        for (auto *call = LLVMGetFirstInstruction(block); call != nullptr;
             call = LLVMGetNextInstruction(call)) {
          if (LLVMIsACallInst(call) == nullptr ||
              LLVMGetCalledValue(call) != LLVMGetNamedFunction(module, snapshot)) {
            continue;
          }
          auto *output = LLVMGetOperand(call, 0);
          const Owner<LLVMBuilderRef, LLVMDisposeBuilder> builder(
              LLVMCreateBuilderInContext(LLVMGetModuleContext(module)));
          LLVMPositionBuilderBefore(builder.get(), call);
          if (escape) {
            auto *pointer = LLVMPointerTypeInContext(LLVMGetModuleContext(module), 0);
            auto *global = LLVMAddGlobal(module, pointer, "escaped_result");
            LLVMSetInitializer(global, LLVMConstNull(pointer));
            LLVMBuildStore(builder.get(), output, global);
          } else {
            LLVMBuildStore(builder.get(),
                           LLVMConstInt(LLVMInt32TypeInContext(LLVMGetModuleContext(module)), 0, 0),
                           output);
            LLVMSetOperand(call, 1, output);
          }
          changed = true;
        }
      }
      require(changed, "The independent caller has an actual aggregate-return invocation");
    });
    auto modules = inputs.modules();
    rejected(modules, "parameter contract");
    std::ranges::reverse(modules);
    rejected(modules, "parameter contract");
  }
}
}

extern "C" void aot_test_event(const unsigned event) noexcept {
  if (event == 1) {
    ++started;
  } else if (event == 2) {
    ++finished;
  } else {
    std::terminate();
  }
}

int main() try {
  lifetime(false);
  lifetime(true);
  return_contract();
  contracts();
  aggregate_contracts();
  import_contracts();
  import_call_contracts();
  import_module_contracts();
  native_imports();
  import_process_isolation();
  imported_channel();
  cached_code();
  source_intervals();
  const ImportInputs unbound;
  rejected_imports(unbound.modules(), {}, "unresolved native symbol");
  std::cout << "Verified joint native fusion, prelink contracts, actual lifecycle and shared "
               "ownership.\n";
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
