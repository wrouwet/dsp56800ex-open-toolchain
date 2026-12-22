//===-- DSCAGUOpt.cpp - Pointer arithmetic in address registers -----------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Instruction selection puts every i32 value in an accumulator, so a pointer
// that is only used as an address is computed in A..D and copied to an
// address register before each access. This pass (machine SSA, before
// register allocation) finds such pointer webs and moves them to the AGU:
//
//   - A web grows from each value copied to an address register, back
//     through PHIs, copies, additions of a constant (ADD.L #, INC.L, DEC.L,
//     or ADD of a MOVE.L # constant; -> ADDA), additions of any other
//     value (-> ADDA Rm,Rn, the value copied to an address register: a
//     variable step, which MachineLICM then hoists), LSRR #1 of a
//     byte address (-> LSRA) and constants (-> MOVE.L #,Rn).
//   - A definition that can't be done in the AGU (a pointer loaded from
//     memory, as f->h in a loop over a struct's array) is an input of the
//     web: its value is copied to an address register once, after its
//     definition, and the web uses the copy. (Before, such a web stayed in
//     the accumulators, and every access paid a copy.)
//   - If every other definition in the web converts, its registers become
//     AGU registers; other users get a copy back to an accumulator.
//
// Then accesses at offset 0 whose base is only otherwise used by an ADDA of
// the access size (1 word, 2 for a long) become post-increment accesses,
// X:(Rn)+.
//
//===----------------------------------------------------------------------===//

#include "DSC.h"
#include "DSCInstrInfo.h"
#include "DSCSubtarget.h"
#include "llvm/ADT/SetVector.h"
#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineLoopInfo.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/InitializePasses.h"
#include "llvm/Support/CommandLine.h"

using namespace llvm;

#define DEBUG_TYPE "dsc-agu-opt"

static cl::opt<bool> HoistCopies("dsc-agu-hoist", cl::Hidden, cl::init(true),
                                 cl::desc("Hoist loop-invariant copies to the AGU"));

namespace {
class DSCAGUOpt : public MachineFunctionPass {
public:
  static char ID;
  DSCAGUOpt() : MachineFunctionPass(ID) {}

  StringRef getPassName() const override {
    return "DSC pointer arithmetic in address registers";
  }

  bool runOnMachineFunction(MachineFunction &MF) override;

  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<MachineLoopInfoWrapperPass>();
    AU.addPreserved<MachineLoopInfoWrapperPass>();
    MachineFunctionPass::getAnalysisUsage(AU);
  }

private:
  MachineRegisterInfo *MRI = nullptr;
  const TargetInstrInfo *TII = nullptr;

  bool isAGU(Register R) const {
    return R.isVirtual() &&
           DSC::AGUSPRegClass.hasSubClassEq(MRI->getRegClass(R));
  }
  bool isACC(Register R) const {
    return R.isVirtual() && MRI->getRegClass(R) == &DSC::ACCRegClass;
  }
  // The constant of a MOV32ri with an immediate, if R is one.
  bool constantOf(Register R, int64_t &Imm) const;
  bool deadSR(const MachineInstr &MI) const;
  bool collectWeb(Register Seed, SetVector<Register> &Web,
                  SetVector<Register> &Inputs) const;
  void convertWeb(const SetVector<Register> &Web, const SetVector<Register> &Inputs);
  bool moveWebs(MachineFunction &MF);
  bool postIncrement(MachineFunction &MF);
  bool hoistCopies(MachineFunction &MF, MachineLoopInfo &MLI);
};
} // namespace

char DSCAGUOpt::ID = 0;

INITIALIZE_PASS_BEGIN(DSCAGUOpt, DEBUG_TYPE, "DSC AGU pointer arithmetic", false,
                      false)
INITIALIZE_PASS_DEPENDENCY(MachineLoopInfoWrapperPass)
INITIALIZE_PASS_END(DSCAGUOpt, DEBUG_TYPE, "DSC AGU pointer arithmetic", false,
                    false)

FunctionPass *llvm::createDSCAGUOptPass() { return new DSCAGUOpt(); }

bool DSCAGUOpt::constantOf(Register R, int64_t &Imm) const {
  if (!R.isVirtual())
    return false;
  MachineInstr *Def = MRI->getVRegDef(R);
  if (!Def || Def->getOpcode() != DSC::MOV32ri || !Def->getOperand(1).isImm())
    return false;
  Imm = Def->getOperand(1).getImm();
  return true;
}

bool DSCAGUOpt::deadSR(const MachineInstr &MI) const {
  for (const MachineOperand &MO : MI.implicit_operands())
    if (MO.isReg() && MO.isDef() && MO.getReg() == DSC::SR && !MO.isDead())
      return false;
  return true;
}

// The web of accumulator registers that Seed's value flows from, and its
// inputs: values whose definitions can't be done in the AGU (loads), copied
// to the AGU once. False if the web can't move.
bool DSCAGUOpt::collectWeb(Register Seed, SetVector<Register> &Web,
                           SetVector<Register> &Inputs) const {
  SmallVector<Register, 8> Work{Seed};
  Web.insert(Seed);
  while (!Work.empty()) {
    Register R = Work.pop_back_val();
    MachineInstr *Def = MRI->getVRegDef(R);
    if (!Def)
      return false;
    auto Add = [&](Register X) {
      if (X.isPhysical())
        return DSC::AGURegClass.contains(X); // e.g. a pointer argument in R2
      if (!X.isVirtual())
        return false;
      if (isAGU(X))
        return true; // a copy from the AGU: the end of the web
      if (!isACC(X))
        return false;
      if (Web.insert(X))
        Work.push_back(X);
      return true;
    };
    int64_t Imm;
    switch (Def->getOpcode()) {
    case TargetOpcode::PHI:
      for (unsigned I = 1; I < Def->getNumOperands(); I += 2)
        if (!Add(Def->getOperand(I).getReg()))
          return false;
      break;
    case TargetOpcode::COPY:
      if (!Add(Def->getOperand(1).getReg()))
        return false;
      break;
    case DSC::ADD32rr: {
      if (!deadSR(*Def))
        return false;
      Register A = Def->getOperand(1).getReg(), B = Def->getOperand(2).getReg();
      if (constantOf(B, Imm) && Add(A))
        break;
      if (constantOf(A, Imm) && Add(B))
        break;
      // Pointer plus a variable (a variable step, or base + index outside
      // the loop): the pointer side joins the web, the other is copied to an
      // address register. Prefer as the pointer a value already in the web,
      // a PHI (an induction variable) or a copy from the AGU.
      if (!constantOf(A, Imm) && !constantOf(B, Imm)) {
        auto IsPtr = [&](Register X) {
          if (Web.count(X) || isAGU(X))
            return true;
          MachineInstr *XD = X.isVirtual() ? MRI->getVRegDef(X) : nullptr;
          return XD && (XD->isPHI() ||
                        (XD->isCopy() && (isAGU(XD->getOperand(1).getReg()) ||
                                          XD->getOperand(1).getReg().isPhysical())));
        };
        if (IsPtr(B) && !IsPtr(A))
          std::swap(A, B);
        if (Add(A))
          break;
      }
      return false;
    }
    case DSC::ADD32ri:
    case DSC::INC32:
    case DSC::DEC32:
      if (!deadSR(*Def) || !Add(Def->getOperand(1).getReg()))
        return false;
      break;
    case DSC::SRL32ri:
      if (!deadSR(*Def) || Def->getOperand(2).getImm() != 1 ||
          !Add(Def->getOperand(1).getReg()))
        return false;
      break;
    case DSC::MOV32ri:
      break;
    default:
      // An input (not the seed itself: its copy is all there is to save).
      if (R == Seed || Def->getNumDefs() != 1)
        return false;
      Inputs.insert(R);
      break;
    }
  }
  for (Register R : Inputs)
    Web.remove(R);
  if (Web.empty())
    return false;
  // PHIs outside the web can't take an AGU value without a copy in the
  // predecessor; keep it simple and give up.
  for (Register R : Web)
    for (MachineInstr &U : MRI->use_nodbg_instructions(R))
      if (U.isPHI() && !Web.count(U.getOperand(0).getReg()))
        return false;
  return true;
}

void DSCAGUOpt::convertWeb(const SetVector<Register> &Web,
                           const SetVector<Register> &Inputs) {
  // Inputs: one copy to the AGU after the definition; the web's
  // instructions use it.
  for (Register R : Inputs) {
    MachineInstr *Def = MRI->getVRegDef(R);
    MachineBasicBlock &MBB = *Def->getParent();
    auto At = Def->isPHI() ? MBB.getFirstNonPHI() : std::next(Def->getIterator());
    Register A = MRI->createVirtualRegister(&DSC::AGURegClass);
    BuildMI(MBB, At, Def->getDebugLoc(), TII->get(TargetOpcode::COPY), A).addReg(R);
    SmallVector<MachineOperand *, 4> InWeb;
    for (MachineOperand &MO : MRI->use_nodbg_operands(R)) {
      MachineInstr &U = *MO.getParent();
      if (U.getNumOperands() > 0 && U.getOperand(0).isReg() && U.getOperand(0).isDef() &&
          Web.count(U.getOperand(0).getReg()))
        InWeb.push_back(&MO);
    }
    for (MachineOperand *MO : InWeb) {
      MO->setReg(A);
      MO->setIsKill(false);
    }
  }
  // Users outside the web (compares, data arithmetic) get a copy back.
  for (Register R : Web) {
    SmallVector<MachineOperand *, 4> Foreign;
    for (MachineOperand &MO : MRI->use_nodbg_operands(R)) {
      MachineInstr &U = *MO.getParent();
      if (U.isPHI() || (U.isCopy() && isAGU(U.getOperand(0).getReg())))
        continue;
      if (U.getNumOperands() > 0 && U.getOperand(0).isReg() &&
          U.getOperand(0).isDef() && Web.count(U.getOperand(0).getReg()))
        continue;
      Foreign.push_back(&MO);
    }
    for (MachineOperand *MO : Foreign) {
      MachineInstr &U = *MO->getParent();
      Register C = MRI->createVirtualRegister(&DSC::ACCRegClass);
      BuildMI(*U.getParent(), U, U.getDebugLoc(), TII->get(TargetOpcode::COPY), C)
          .addReg(R);
      MO->setReg(C);
      MO->setIsKill(false);
    }
  }
  for (Register R : Web) {
    MRI->setRegClass(R, &DSC::AGURegClass);
    MachineInstr *Def = MRI->getVRegDef(R);
    MachineBasicBlock &MBB = *Def->getParent();
    DebugLoc DL = Def->getDebugLoc();
    int64_t Imm;
    switch (Def->getOpcode()) {
    case DSC::ADD32rr: {
      Register A = Def->getOperand(1).getReg(), B = Def->getOperand(2).getReg();
      if (!constantOf(A, Imm) && !constantOf(B, Imm)) {
        // ADDA Rm,Rn: the operand outside the web goes to an address register.
        if (!Web.count(A) && !isAGU(A))
          std::swap(A, B);
        Register Step = B;
        if (!Web.count(B) && !isAGU(B)) {
          // Not N: N holds X:(Rn+N) distances.
          Step = MRI->createVirtualRegister(&DSC::AGURRegClass);
          BuildMI(MBB, *Def, DL, TII->get(TargetOpcode::COPY), Step).addReg(B);
        }
        BuildMI(MBB, *Def, DL, TII->get(DSC::ADDArr), R).addReg(A).addReg(Step);
        Def->eraseFromParent();
        break;
      }
      if (!(constantOf(B, Imm) && Web.count(A)) &&
          !(constantOf(B, Imm) && isAGU(A)))
        std::swap(A, B);
      constantOf(B, Imm);
      BuildMI(MBB, *Def, DL, TII->get(DSC::ADDAri), R).addReg(A).addImm(Imm);
      Def->eraseFromParent();
      if (!Web.count(B) && MRI->use_nodbg_empty(B))
        MRI->getVRegDef(B)->eraseFromParent();
      break;
    }
    case DSC::ADD32ri:
    case DSC::INC32:
    case DSC::DEC32: {
      int64_t K = Def->getOpcode() == DSC::INC32   ? 1
                  : Def->getOpcode() == DSC::DEC32 ? -1
                                                   : Def->getOperand(2).getImm();
      BuildMI(MBB, *Def, DL, TII->get(DSC::ADDAri), R)
          .addReg(Def->getOperand(1).getReg())
          .addImm(K);
      Def->eraseFromParent();
      break;
    }
    case DSC::SRL32ri:
      BuildMI(MBB, *Def, DL, TII->get(DSC::LSRA), R)
          .addReg(Def->getOperand(1).getReg());
      Def->eraseFromParent();
      break;
    case DSC::MOV32ri: {
      MachineOperand Op = Def->getOperand(1);
      BuildMI(MBB, *Def, DL, TII->get(DSC::MOVAri), R).add(Op);
      Def->eraseFromParent();
      break;
    }
    default: // PHI, COPY: the new register class is all it takes
      break;
    }
  }
  // Copies between AGU registers left over: use the source directly.
  for (Register R : Web) {
    SmallVector<MachineInstr *, 4> Copies;
    for (MachineInstr &U : MRI->use_nodbg_instructions(R))
      if (U.isCopy() && U.getOperand(0).getReg().isVirtual() &&
          isAGU(U.getOperand(0).getReg()))
        Copies.push_back(&U);
    for (MachineInstr *C : Copies) {
      Register D = C->getOperand(0).getReg();
      MRI->constrainRegClass(R, MRI->getRegClass(D));
      MRI->replaceRegWith(D, R);
      C->eraseFromParent();
    }
  }
}

bool DSCAGUOpt::moveWebs(MachineFunction &MF) {
  // Seeds: accumulator values copied to an address register.
  SetVector<Register> Seeds;
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &MI : MBB)
      if (MI.isCopy() && isAGU(MI.getOperand(0).getReg()) &&
          isACC(MI.getOperand(1).getReg()))
        Seeds.insert(MI.getOperand(1).getReg());
  bool Changed = false;
  DenseSet<Register> Done;
  for (Register S : Seeds) {
    if (Done.count(S) || !isACC(S))
      continue;
    SetVector<Register> Web, Inputs;
    bool OK = collectWeb(S, Web, Inputs);
    Done.insert(Web.begin(), Web.end());
    if (!OK)
      continue;
    convertWeb(Web, Inputs);
    Changed = true;
  }
  return Changed;
}

bool DSCAGUOpt::postIncrement(MachineFunction &MF) {
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    // Collect first: the transformation erases the increment, which is
    // often the next instruction.
    SmallVector<MachineInstr *, 8> Accesses;
    for (MachineInstr &MI : MBB)
      Accesses.push_back(&MI);
    SmallPtrSet<MachineInstr *, 8> Erased;
    for (MachineInstr *MIp : Accesses) {
      if (Erased.count(MIp))
        continue;
      MachineInstr &MI = *MIp;
      unsigned Opc = MI.getOpcode(), NewOpc, Step;
      unsigned BaseIdx = 1;
      switch (Opc) {
      case DSC::LD16ri: NewOpc = DSC::LD16pi; Step = 1; break;
      case DSC::LD32ri: NewOpc = DSC::LD32pi; Step = 2; break;
      case DSC::LDFri: NewOpc = DSC::LDFpi; Step = 2; break;
      case DSC::ST16ri: NewOpc = DSC::ST16pi; Step = 1; break;
      case DSC::ST32ri: NewOpc = DSC::ST32pi; Step = 2; break;
      case DSC::LDS8ri: NewOpc = DSC::LDS8pi; Step = 1; break;
      case DSC::LDZ8ri: NewOpc = DSC::LDZ8pi; Step = 1; break;
      case DSC::ST8ri: NewOpc = DSC::ST8pi; Step = 1; break;
      default: continue;
      }
      MachineOperand &BaseMO = MI.getOperand(BaseIdx);
      if (!BaseMO.isReg() || !MI.getOperand(BaseIdx + 1).isImm() ||
          MI.getOperand(BaseIdx + 1).getImm() != 0)
        continue;
      Register Base = BaseMO.getReg();
      if (!isAGU(Base))
        continue;
      // The base's only other use: Next = ADDA #Step,Base, later in this block.
      MachineInstr *Inc = nullptr;
      unsigned Uses = 0;
      for (MachineInstr &U : MRI->use_nodbg_instructions(Base)) {
        ++Uses;
        if (&U != &MI && U.getOpcode() == DSC::ADDAri &&
            U.getOperand(2).isImm() && U.getOperand(2).getImm() == Step &&
            U.getParent() == &MBB)
          Inc = &U;
      }
      if (!Inc || Uses != 2)
        continue;
      Register Next = Inc->getOperand(0).getReg();
      // The increment may come before the access if nothing in between
      // uses its result (the result is then defined later, by the access).
      bool OK = false;
      for (auto I = std::next(MI.getIterator()); I != MBB.end(); ++I)
        if (&*I == Inc) {
          OK = true;
          break;
        }
      if (!OK) {
        for (auto I = std::next(Inc->getIterator()); I != MBB.end(); ++I) {
          if (&*I == &MI) {
            OK = true;
            break;
          }
          if (I->readsRegister(Next, nullptr))
            break;
        }
        if (MI.readsRegister(Next, nullptr))
          OK = false;
      }
      if (!OK)
        continue;
      MRI->constrainRegClass(Next, &DSC::AGURegClass);
      MachineInstrBuilder B =
          BuildMI(MBB, MI, MI.getDebugLoc(), TII->get(NewOpc));
      if (MI.mayLoad())
        B.add(MI.getOperand(0)).addDef(Next).addReg(Base);
      else
        B.addDef(Next).add(MI.getOperand(0)).addReg(Base);
      B.cloneMemRefs(MI);
      Erased.insert(Inc);
      Inc->eraseFromParent();
      MI.eraseFromParent();
      Changed = true;
    }
  }
  return Changed;
}

// Copies of a loop-invariant accumulator value to an address register (an
// X:(Rn+N) distance, a variable step) are made where instruction selection
// needed them, inside the loop; MachineLICM leaves copies alone. Move them
// to the preheader, one per value and register class.
bool DSCAGUOpt::hoistCopies(MachineFunction &MF, MachineLoopInfo &MLI) {
  bool Changed = false;
  for (MachineLoop *L : MLI.getLoopsInPreorder()) {
    MachineBasicBlock *Pre = L->getLoopPreheader();
    if (!Pre)
      continue;
    DenseMap<std::pair<unsigned, const TargetRegisterClass *>, Register> Hoisted;
    for (MachineBasicBlock *MBB : L->blocks()) {
      for (MachineInstr &MI : llvm::make_early_inc_range(*MBB)) {
        if (!MI.isCopy())
          continue;
        Register Dst = MI.getOperand(0).getReg(), Src = MI.getOperand(1).getReg();
        if (!Dst.isVirtual() || !isAGU(Dst) || !Src.isVirtual())
          continue;
        MachineInstr *Def = MRI->getVRegDef(Src);
        if (!Def || L->contains(Def->getParent()))
          continue;
        const TargetRegisterClass *RC = MRI->getRegClass(Dst);
        auto Key = std::make_pair(Src.id(), RC);
        auto It = Hoisted.find(Key);
        if (It != Hoisted.end()) {
          MRI->replaceRegWith(Dst, It->second);
          MI.eraseFromParent();
        } else {
          Pre->splice(Pre->getFirstTerminator(), MBB, MI.getIterator());
          MI.getOperand(1).setIsKill(false);
          Hoisted[Key] = Dst;
        }
        Changed = true;
      }
    }
  }
  return Changed;
}

bool DSCAGUOpt::runOnMachineFunction(MachineFunction &MF) {
  if (skipFunction(MF.getFunction()))
    return false;
  MRI = &MF.getRegInfo();
  TII = MF.getSubtarget().getInstrInfo();
  bool Changed = moveWebs(MF);
  Changed |= postIncrement(MF);
  if (HoistCopies)
    Changed |= hoistCopies(MF, getAnalysis<MachineLoopInfoWrapperPass>().getLI());
  return Changed;
}
