// SPDX-License-Identifier: GPL-3.0-only
#include "aot/llvm.hpp"

#include "llvm-c/Core.h"
#include "llvm-c/Support.h"
#include "llvm-c/Types.h"
#include "llvm/ADT/SmallPtrSet.h"
#if defined(__APPLE__)
#include "llvm/ADT/APInt.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Value.h"
#include "llvm/Support/Casting.h"
#endif

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace blofeld::host::aot::detail {
namespace {
void symbol(LLVMValueRef value, const Imports &imports) {
  if (LLVMIsDeclaration(value) == 0 || LLVMGetFirstUse(value) == nullptr ||
      (LLVMIsAFunction(value) != nullptr && LLVMGetIntrinsicID(value) != 0)) {
    return;
  }
  std::size_t size = 0;
  const auto *name = LLVMGetValueName2(value, &size);
  const std::string text(name, size);
  // The native ORC platform owns this DSO handle and its destructor registrations.
  if (text == "__dso_handle") { return; }
  if (imports.contains(text)) { return; }
  if (LLVMSearchForAddressOfSymbol(text.c_str()) == nullptr) {
    throw std::invalid_argument("AOT unresolved native symbol: " + text);
  }
}

bool absolute_address(LLVMValueRef address) {
  if (LLVMIsConstant(address) == 0 || LLVMIsNull(address) != 0) { return false; }
#if defined(__APPLE__)
  // libc++ uses alignment-sized sentinel pointers inside Mach-O's unmapped page zero.
  if (const auto *integer = llvm::dyn_cast<llvm::ConstantInt>(llvm::unwrap(address))) {
    constexpr unsigned low_page_bytes = 4096;
    return !integer->getValue().ult(low_page_bytes);
  }
#endif
  return true;
}
}

void validate_symbols(LLVMModuleRef module, const Imports &imports) {
  for (const auto &[name, entry] : imports) {
    static_cast<void>(entry);
    if (LLVMGetNamedFunction(module, name.c_str()) == nullptr) {
      throw std::invalid_argument("AOT native import is missing from IR: " + name);
    }
  }
  std::vector<LLVMValueRef> pending;
  for (auto *function = LLVMGetFirstFunction(module); function != nullptr;
       function = LLVMGetNextFunction(function)) {
    symbol(function, imports);
    for (auto *block = LLVMGetFirstBasicBlock(function); block != nullptr;
         block = LLVMGetNextBasicBlock(block)) {
      for (auto *instruction = LLVMGetFirstInstruction(block); instruction != nullptr;
           instruction = LLVMGetNextInstruction(instruction)) {
        pending.push_back(instruction);
      }
    }
  }
  for (auto *global = LLVMGetFirstGlobal(module); global != nullptr;
       global = LLVMGetNextGlobal(global)) {
    symbol(global, imports);
    pending.push_back(global);
  }
  llvm::SmallPtrSet<LLVMValueRef, 32> visited;
  while (!pending.empty()) {
    auto *value = pending.back();
    pending.pop_back();
    if (value == nullptr || !visited.insert(value).second || LLVMIsAUser(value) == nullptr) {
      continue;
    }
    const bool cast =
        (LLVMIsAConstantExpr(value) != nullptr && LLVMGetConstOpcode(value) == LLVMIntToPtr) ||
        (LLVMIsAInstruction(value) != nullptr && LLVMGetInstructionOpcode(value) == LLVMIntToPtr);
    if (cast && absolute_address(LLVMGetOperand(value, 0))) {
      throw std::invalid_argument("AOT input embeds an absolute host pointer");
    }
    for (int operand = 0; operand < LLVMGetNumOperands(value); ++operand) {
      pending.push_back(LLVMGetOperand(value, static_cast<unsigned>(operand)));
    }
  }
}
}
