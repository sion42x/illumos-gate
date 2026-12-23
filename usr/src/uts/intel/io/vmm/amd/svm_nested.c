/*
 * This file and its contents are supplied under the terms of the
 * Common Development and Distribution License ("CDDL"), version 1.0.
 * You may only use this file in accordance with the terms of version
 * 1.0 of the CDDL.
 *
 * A full copy of the text of the CDDL should have accompanied this
 * source.  A copy of the CDDL is also available via the Internet at
 * http://www.illumos.org/license/CDDL.
 */

/*
 * Copyright 2026 Oxide Computer Company
 */

/*
 * Nested SVM
 *
 * This is a prototype which lets a bhyve guest (L1) use SVM to run guests of
 * its own (L2).  It is off unless the `svm_nested` tunable is set before the
 * VM's vCPUs are created.
 *
 * Theory of Operation
 *
 * L1 believes it owns a VMCB (called vmcb12 here) at a guest-physical address
 * of its choosing, and that VMRUN makes the processor run L2 from it.  The
 * processor never sees vmcb12.  Each vCPU instead has two hardware VMCBs:
 *
 *	vmcb01	The VMCB bhyve has always used to run L1.  While L2 runs it
 *		holds L1's state as of the VMRUN, which is exactly the "host
 *		save area" the architecture restores on #VMEXIT.
 *	vmcb02	Built from vmcb12 by svm_nested_vmrun() and used to run L2.
 *
 * svm_vcpu`vmcb always refers to whichever of the two the vCPU would run
 * next, so the register accessors and the instruction emulation in svm.c
 * operate on the level which took the exit without knowing about nesting.
 *
 * Entering L2: VMRUN is intercepted in vmcb01.  svm_nested_vmrun() checks the
 * instruction's preconditions, copies the L2 state and controls out of vmcb12
 * into vmcb02, merges intercepts, and switches svm_vcpu`vmcb.  The segment
 * and descriptor table bases are sign-extended on the way, as the processor
 * would have done.  State which
 * VMRUN does not switch (the general purpose registers other than %rax, the
 * FPU, %dr0-3, and everything VMLOAD/VMSAVE cover) is simply left alone or,
 * for the VMLOAD set, copied between vmcb01 and vmcb02, since svm_launch()
 * does a VMLOAD/VMSAVE of whichever VMCB it runs.
 *
 * Leaving L2: a #VMEXIT from vmcb02 is offered to svm_nested_exit().  If L1
 * asked to intercept it, nsvm_vmexit() writes the L2 state and exit
 * information into vmcb12 and switches back to vmcb01.  Otherwise the exit is
 * processed by svm_vmexit() as if L1 had taken it, which is what hardware
 * would have done with an event L1 chose not to intercept.  HLT is the one
 * exit for which that is not enough: what wakes a halted L2 is an interrupt
 * for L1, which is masked by the IF L1 had at VMRUN (sn_hif), not by L2's.
 *
 * Interrupts: bhyve injects L1's interrupts itself, so "a physical interrupt
 * arrived while L2 was running" has to be synthesized.  Before each entry to
 * L2, svm_nested_entry() checks for an NMI or interrupt pending for L1 and,
 * if there is one, performs a #VMEXIT(NMI) or #VMEXIT(INTR) to L1 without
 * consuming it.  L1 then takes it through the ordinary injection path once it
 * sets GIF.  The exception is a VMRUN which asks for an event to be injected:
 * L2 is entered first, and made to leave again once the event is delivered,
 * because that is the order the processor uses and hypervisors rely on it.
 * To keep all of this tractable, vmcb12 must intercept INTR and NMI and
 * must set V_INTR_MASKING; VMRUN fails with VMEXIT_INVALID otherwise.  Every
 * hypervisor we care about does so.
 *
 * While L1's GIF is clear, svm.c holds back NMIs and interrupts for L1 and
 * does not arm the interrupt window, because the window would fire while L1
 * was still unable to accept the event.  It learns that GIF has been set by
 * intercepting STGI.
 *
 * L1 Acceleration
 *
 * Each exit from L2 which goes to L1 costs L1 a CLGI, a VMSAVE, two VMLOADs
 * and an STGI around its VMRUN.  Emulating all five would make every such
 * exit six exits.  Where the processor can, it is made to execute them for
 * L1 instead, by enabling two features in vmcb01 once L1 has set EFER.SVME:
 *
 * - Virtual VMLOAD/VMSAVE.  The processor translates %rax through bhyve's
 *   table for L1 and performs the instruction on L1's own state.
 * - Virtual GIF.  The processor keeps L1's GIF in vmcb01 (V_GIF) and STGI
 *   and CLGI update it without exiting.  bhyve reads it there to decide
 *   whether L1 can take an interrupt, and intercepts STGI only while an
 *   event is waiting for it (svm_nested_want_stgi()).
 *
 * Neither is ever enabled in vmcb02, which always intercepts all of the SVM
 * instructions: without the virtualization, VMLOAD and VMSAVE executed in a
 * guest would use %rax as a host-physical address.
 *
 * Nested paging: when vmcb12 enables nested paging, L2 must run on a table
 * mapping L2-physical to host-physical addresses, which is the composition of
 * L1's nested page table (L2 GPA to L1 GPA) and bhyve's (L1 GPA to host).
 * Hardware cannot compose them, so each vCPU owns a shadow table which is
 * filled on demand by nsvm_shadow_fill() from #VMEXIT(NPF).  The shadow is
 * treated as a software TLB: it may hold stale translations for exactly as
 * long as a real TLB could, so it is discarded whenever L1 does anything
 * which would flush the real one (TLB_CONTROL set in vmcb12, a different
 * ASID, a different nCR3) and whenever bhyve's own table changes generation.
 * This is expensive when L1 flushes often.  Sharing a shadow between vCPUs
 * and validating it instead of discarding it is the obvious next step, and is
 * deliberately not attempted here.
 *
 * INVLPGA flushes the host ASID which L2 runs under and leaves the shadow
 * alone.  That is right only if the processor, too, may keep a guest-physical
 * translation across INVLPGA, which has not been established.
 *
 * An exit to fill the shadow can interrupt the delivery of an event.  The
 * processor reports the event in EXITINTINFO, and it is injected again; for
 * a software interrupt which L1 injected, with the next %rip L1 supplied
 * (nsvm_replay_soft_event()).
 *
 * A page is mapped writable in the shadow through a write hold on L1's
 * memory, which marks it dirty in bhyve's table when dirty tracking is on,
 * and every operation on bhyve's dirty bits advances the table generation.
 * Writes by L2 should therefore be tracked, with reads of pages L1 already
 * considers dirty counted as writes.  This has not been tested.
 *
 * When vmcb12 does not enable nested paging, L1 is shadowing L2's page tables
 * itself, and L2 runs directly on bhyve's table for L1.
 *
 * State Ownership
 *
 * All of struct svm_nested, vmcb02 and the shadow table belong to one vCPU
 * and are only touched by the thread running that vCPU, with the vCPU out of
 * guest context.  Nothing here takes a lock of its own.
 *
 * Invariants
 *
 * - vmcb02 always intercepts everything vmcb01 does, less the intercepts
 *   bhyve uses to manage L1's own interrupt and %cr0 state.  L1 can add
 *   intercepts but never remove one.  Dropping the %cr0 write intercept has
 *   a cost: bhyve also uses it to keep CD and NW off the processor, and they
 *   are only cleared from what vmcb12 holds at VMRUN.  If L1 does not
 *   intercept %cr0 writes, L2 can set them and run with caching disabled.
 * - L1 never chooses the ASID, nCR3, I/O map or MSR map the processor uses.
 * - The shadow table only holds frames which bhyve's table mapped for L1 at
 *   generation sn_shadow_l0gen.  Guest memory is not freed without advancing
 *   that generation, and the shadow is emptied before L2 next runs.
 *
 * Not Supported
 *
 * - Saving, restoring or migrating a VM whose vCPUs are running L2: the
 *   nested state is not part of the exported device state.  Nothing refuses
 *   the attempt, which would export L2's registers as the vCPU's.
 * - AVIC, vGIF, virtual VMLOAD/VMSAVE, LBR virtualization and TSC ratio
 *   control for L2 (as opposed to for L1, above).  None are advertised to L1.
 * - Cache-type attributes on memory mapped through the shadow table.
 */

#include <sys/cdefs.h>

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/kmem.h>
#include <sys/atomic.h>
#include <sys/sdt.h>
#include <sys/mman.h>
#include <sys/hma.h>
#include <sys/cpu.h>
#include <sys/cpuvar.h>

#include <sys/x86_archext.h>
#include <sys/controlregs.h>
#include <sys/trap.h>
#include <vm/hat.h>
#include <vm/as.h>
#include <vm/hat_i86.h>

#include <machine/cpufunc.h>
#include <machine/psl.h>
#include <machine/md_var.h>
#include <machine/reg.h>
#include <machine/specialreg.h>
#include <machine/vmm.h>
#include <machine/vmm_dev.h>
#include <sys/vmm_instruction_emul.h>
#include <sys/vmm_vm.h>
#include <sys/vmm_kernel.h>

#include "vmm_lapic.h"
#include "vlapic.h"

#include "vmcb.h"
#include "svm.h"
#include "svm_softc.h"
#include "svm_msr.h"
#include "svm_nested.h"

/*
 * Allow guests to use SVM.  Only consulted when a vCPU is created, so it must
 * be set before the VM is.
 */
int svm_nested = 0;

/*
 * Bound on the page table pages one vCPU's shadow table may hold before it is
 * discarded and refilled.  The default maps 32 GiB at 4 KiB granularity.
 */
uint_t svm_nested_shadow_max_pages = 16384;

/*
 * Advertise SVM in CPUID to every guest created while svm_nested is set,
 * whether or not userspace did.  This spares a test system a control plane
 * which knows how to ask for it.
 */
int svm_nested_cpuid_force = 1;

/*
 * Let the processor execute STGI/CLGI and VMLOAD/VMSAVE for L1, where it can.
 * Consulted when L1 sets EFER.SVME.
 */
int svm_nested_vgif = 1;
int svm_nested_vls = 1;

/* ASIDs advertised to L1.  They are never used by hardware. */
#define	NSVM_NASID		0x1000

#define	NPT_P			(1ULL << 0)
#define	NPT_W			(1ULL << 1)
#define	NPT_U			(1ULL << 2)
#define	NPT_A			(1ULL << 5)
#define	NPT_D			(1ULL << 6)
#define	NPT_PS			(1ULL << 7)
#define	NPT_LARGE_PAT		(1ULL << 12)
#define	NPT_NX			(1ULL << 63)
#define	NPT_ADDR_MASK		0x000ffffffffff000ULL
#define	NPT_LEVELS		4
#define	NPT_SHIFT(lvl)		(PAGESHIFT + 9 * (lvl))
#define	NPT_INDEX(gpa, lvl)	(((gpa) >> NPT_SHIFT(lvl)) & 0x1ff)

/* %cr0 bits which L1 may set for L2 but which L2 does not run with */
#define	NSVM_CR0_HIDDEN		(CR0_CD | CR0_NW)

/* CPUID Fn8000_000A %edx bits without names in x86_archext.h */
#define	NSVM_CPUID_PAUSE_FILTER	(1 << 10)
#define	NSVM_CPUID_VLS		(1 << 15)
#define	NSVM_CPUID_VGIF		(1 << 16)

/* SVM instructions which a nested guest's VMCB must always intercept */
#define	NSVM_L2_INSN_INTCPT	(VMCB_INTCPT_VMRUN | VMCB_INTCPT_VMLOAD | \
	VMCB_INTCPT_VMSAVE | VMCB_INTCPT_STGI | VMCB_INTCPT_CLGI | \
	VMCB_INTCPT_SKINIT)

typedef enum nsvm_fill {
	NF_RETRY,	/* the shadow now maps the page: resume L2 */
	NF_REFLECT,	/* L1's table does not allow the access */
	NF_FATAL,	/* the access cannot be resolved at all */
} nsvm_fill_t;

typedef enum nsvm_zap {
	NZ_L1_FLUSH,
	NZ_L1_NCR3,
	NZ_L0_GEN,
	NZ_FULL,
	NZ_CLEANUP,
} nsvm_zap_t;

static inline bool
nsvm_enabled(const struct svm_nested *sn)
{
	return (sn->sn_vmcb02 != NULL);
}

/*
 * Hold one page of L1 memory and return a kernel pointer to it.  The caller
 * releases the hold with vmp_release().
 */
static void *
nsvm_hold(struct svm_vcpu *vcpu, uint64_t gpa, int prot, vm_page_t **vmpp)
{
	vm_client_t *vmc = vm_get_vmclient(vcpu->vcpu);
	vm_page_t *vmp;

	vmp = vmc_hold(vmc, gpa & PAGEMASK, prot);
	if (vmp == NULL) {
		return (NULL);
	}
	*vmpp = vmp;
	if ((prot & PROT_WRITE) != 0) {
		return (vmp_get_writable(vmp));
	}
	return ((void *)vmp_get_readable(vmp));
}

static bool
nsvm_read_u8(struct svm_vcpu *vcpu, uint64_t gpa, uint8_t *valp)
{
	vm_page_t *vmp;
	const uint8_t *page = nsvm_hold(vcpu, gpa, PROT_READ, &vmp);

	if (page == NULL) {
		return (false);
	}
	*valp = page[gpa & PAGEOFFSET];
	(void) vmp_release(vmp);
	return (true);
}

/*
 * Shadow nested page table
 */

static void
nsvm_shadow_zap(struct svm_vcpu *vcpu, nsvm_zap_t why)
{
	struct svm_nested *sn = &vcpu->nested;
	svm_nested_ptp_t *ptp = sn->sn_shadow_pages;

	DTRACE_PROBE3(nsvm__shadow__zap, int, vcpu->vcpuid, int, why,
	    uint_t, sn->sn_shadow_npages);

	while (ptp != NULL) {
		svm_nested_ptp_t *next = ptp->snp_next;

		kmem_free(ptp->snp_va, PAGESIZE);
		kmem_free(ptp, sizeof (*ptp));
		ptp = next;
	}
	sn->sn_shadow_pages = NULL;
	sn->sn_shadow_npages = 0;
	bzero(sn->sn_shadow_root, PAGESIZE);

	/*
	 * The processor may have cached translations (and intermediate
	 * table pointers) from the table just torn down.
	 */
	sn->sn_flush_req = true;
}

/*
 * Map `gpa2` to `pfn` in the shadow table.
 */
static void
nsvm_shadow_map(struct svm_vcpu *vcpu, uint64_t gpa2, pfn_t pfn, bool writable,
    bool executable)
{
	struct svm_nested *sn = &vcpu->nested;
	uint64_t *table = sn->sn_shadow_root;

	for (int lvl = NPT_LEVELS - 1; lvl > 0; lvl--) {
		uint64_t *entp = &table[NPT_INDEX(gpa2, lvl)];

		if ((*entp & NPT_P) == 0) {
			svm_nested_ptp_t *ptp;

			ptp = kmem_alloc(sizeof (*ptp), KM_SLEEP);
			ptp->snp_va = kmem_zalloc(PAGESIZE, KM_SLEEP);
			ptp->snp_next = sn->sn_shadow_pages;
			sn->sn_shadow_pages = ptp;
			sn->sn_shadow_npages++;

			*entp = vtophys(ptp->snp_va) |
			    NPT_P | NPT_W | NPT_U | NPT_A;
		}
		table = (uint64_t *)hat_kpm_pfn2va(btop(*entp & NPT_ADDR_MASK));
	}

	uint64_t pte = ((uint64_t)pfn << PAGESHIFT) | NPT_P | NPT_U | NPT_A;
	if (writable) {
		pte |= NPT_W | NPT_D;
	}
	if (!executable) {
		pte |= NPT_NX;
	}

	uint64_t *leafp = &table[NPT_INDEX(gpa2, 0)];
	const uint64_t old = *leafp;
	*leafp = pte;

	/*
	 * Adding a mapping or adding permissions needs no flush.  Anything
	 * else replaces a translation the processor may have cached.
	 */
	if ((old & NPT_P) != 0 && (old & ~NPT_W & ~NPT_D) != (pte & ~NPT_W &
	    ~NPT_D)) {
		sn->sn_flush_req = true;
	}
}

/*
 * Resolve a nested page fault which L2 took on the shadow table at `gpa2`,
 * by walking L1's nested page table the way the processor would have.
 *
 * On NF_REFLECT, `*rinfop` is the EXITINFO1 which L1 should see.
 */
static nsvm_fill_t
nsvm_shadow_fill(struct svm_vcpu *vcpu, uint64_t gpa2, uint64_t info1,
    uint64_t *rinfop)
{
	struct svm_nested *sn = &vcpu->nested;
	vm_client_t *vmc = vm_get_vmclient(vcpu->vcpu);
	const bool write = (info1 & VMCB_NPF_INFO1_W) != 0;
	const bool exec = (info1 & VMCB_NPF_INFO1_ID) != 0;
	const uint64_t rinfo = info1 & ~(VMCB_NPF_INFO1_P | VMCB_NPF_INFO1_RSV);
	const uint64_t rsvd = ((1ULL << 52) - 1) &
	    ~((1ULL << sn->sn_maxphyaddr) - 1);
	uint64_t table_gpa = sn->sn_shadow_ncr3;
	uint64_t gpa1 = 0;
	bool w_ok = true, x_ok = true, dirty = false;
	vm_page_t *vmp;

	if (sn->sn_shadow_npages >= svm_nested_shadow_max_pages) {
		nsvm_shadow_zap(vcpu, NZ_FULL);
	}

	for (int lvl = NPT_LEVELS - 1; lvl >= 0; lvl--) {
		uint64_t *table, *ptep, pte;

		table = nsvm_hold(vcpu, table_gpa, PROT_READ | PROT_WRITE,
		    &vmp);
		if (table == NULL) {
			/*
			 * L1 pointed its table at something which is not
			 * writable guest memory.
			 */
			return (NF_FATAL);
		}
		ptep = &table[NPT_INDEX(gpa2, lvl)];
		pte = *ptep;

		if ((pte & NPT_P) == 0) {
			(void) vmp_release(vmp);
			*rinfop = rinfo;
			return (NF_REFLECT);
		}
		if ((pte & rsvd) != 0 ||
		    (lvl == NPT_LEVELS - 1 && (pte & NPT_PS) != 0)) {
			(void) vmp_release(vmp);
			*rinfop = rinfo | VMCB_NPF_INFO1_P | VMCB_NPF_INFO1_RSV;
			return (NF_REFLECT);
		}
		/* Every access through a nested table is a user access */
		if ((pte & NPT_U) == 0) {
			(void) vmp_release(vmp);
			*rinfop = rinfo | VMCB_NPF_INFO1_P;
			return (NF_REFLECT);
		}
		if ((pte & NPT_W) == 0) {
			w_ok = false;
		}
		if ((pte & NPT_NX) != 0) {
			x_ok = false;
		}

		if (lvl == 0 || (pte & NPT_PS) != 0) {
			const uint64_t offmask = (1ULL << NPT_SHIFT(lvl)) - 1;

			/*
			 * The address bits of a large leaf below its size are
			 * reserved, apart from bit 12, which is its PAT bit.
			 */
			if ((pte & offmask & NPT_ADDR_MASK & ~NPT_LARGE_PAT) !=
			    0) {
				(void) vmp_release(vmp);
				*rinfop = rinfo | VMCB_NPF_INFO1_P |
				    VMCB_NPF_INFO1_RSV;
				return (NF_REFLECT);
			}
			if ((write && !w_ok) || (exec && !x_ok)) {
				(void) vmp_release(vmp);
				*rinfop = rinfo | VMCB_NPF_INFO1_P;
				return (NF_REFLECT);
			}

			const uint64_t set = NPT_A | (write ? NPT_D : 0);
			if ((pte & set) != set) {
				atomic_or_64(ptep, set);
			}
			dirty = write || (pte & NPT_D) != 0;

			gpa1 = (pte & NPT_ADDR_MASK & ~offmask) |
			    (gpa2 & offmask & PAGEMASK);
			(void) vmp_release(vmp);
			break;
		}

		if ((pte & NPT_A) == 0) {
			atomic_or_64(ptep, NPT_A);
		}
		table_gpa = pte & NPT_ADDR_MASK;
		(void) vmp_release(vmp);
	}

	/*
	 * The page is only made writable once L1's entry is marked dirty, so
	 * that the first write through a clean entry faults and sets it.
	 */
	bool map_w = w_ok && dirty;
	vmp = vmc_hold(vmc, gpa1, PROT_READ | (map_w ? PROT_WRITE : 0));
	if (vmp == NULL && map_w && !write) {
		/* Read-only for L1 itself (a ROM, for example) */
		map_w = false;
		vmp = vmc_hold(vmc, gpa1, PROT_READ);
	}
	if (vmp == NULL) {
		/* Not memory L1 can access this way: device space, or a hole */
		return (NF_FATAL);
	}

	nsvm_shadow_map(vcpu, gpa2, vmp_get_pfn(vmp), map_w, x_ok);
	(void) vmp_release(vmp);

	DTRACE_PROBE4(nsvm__shadow__fill, int, vcpu->vcpuid, uint64_t, gpa2,
	    uint64_t, gpa1, uint64_t, info1);
	return (NF_RETRY);
}

/*
 * vCPU lifecycle
 */

void
svm_nested_vcpu_init(struct svm_vcpu *vcpu)
{
	struct svm_nested *sn = &vcpu->nested;

	bzero(sn, sizeof (*sn));
	sn->sn_gif = true;
	sn->sn_vmcb01 = vcpu->vmcb;
	sn->sn_vmcb01_pa = vcpu->vmcb_pa;
	hma_svm_asid_init(&sn->sn_hma_asid);

	if (svm_nested == 0) {
		return;
	}

	sn->sn_vmcb02 = kmem_zalloc(PAGESIZE, KM_SLEEP);
	VERIFY0((uintptr_t)sn->sn_vmcb02 & PAGEOFFSET);
	sn->sn_vmcb02_pa = vtophys(sn->sn_vmcb02);

	sn->sn_msrpm = vmm_contig_alloc(SVM_MSR_BITMAP_SIZE);
	VERIFY3P(sn->sn_msrpm, !=, NULL);

	sn->sn_shadow_root = kmem_zalloc(PAGESIZE, KM_SLEEP);
	VERIFY0((uintptr_t)sn->sn_shadow_root & PAGEOFFSET);
	sn->sn_shadow_root_pa = vtophys(sn->sn_shadow_root);
	sn->sn_last_ncr3 = UINT64_MAX;
}

void
svm_nested_vcpu_cleanup(struct svm_vcpu *vcpu)
{
	struct svm_nested *sn = &vcpu->nested;

	if (!nsvm_enabled(sn)) {
		return;
	}

	nsvm_shadow_zap(vcpu, NZ_CLEANUP);
	kmem_free(sn->sn_shadow_root, PAGESIZE);
	vmm_contig_free(sn->sn_msrpm, SVM_MSR_BITMAP_SIZE);
	kmem_free(sn->sn_vmcb02, PAGESIZE);
	sn->sn_vmcb02 = NULL;
}

/*
 * L1-visible SVM state outside of the VMCB
 */

/*
 * L1's global interrupt flag.
 */
bool
svm_nested_gif(struct svm_vcpu *vcpu)
{
	const struct svm_nested *sn = &vcpu->nested;

	if (sn->sn_vgif) {
		return ((sn->sn_vmcb01->ctrl.v_irq & V_VGIF_VALUE) != 0);
	}
	return (sn->sn_gif);
}

static void
nsvm_set_gif(struct svm_vcpu *vcpu, bool gif)
{
	struct svm_nested *sn = &vcpu->nested;

	sn->sn_gif = gif;
	if (sn->sn_vgif) {
		struct vmcb_ctrl *c01 = &sn->sn_vmcb01->ctrl;

		if (gif) {
			c01->v_irq |= V_VGIF_VALUE;
		} else {
			c01->v_irq &= ~V_VGIF_VALUE;
		}
		/* If L2 is active, vmcb01 is marked wholly dirty on return */
		if (!sn->sn_active) {
			svm_set_dirty(vcpu, VMCB_CACHE_TPR);
		}
	}
}

/*
 * Turn the processor's execution of STGI/CLGI and VMLOAD/VMSAVE for L1 on or
 * off in vmcb01.  See "L1 Acceleration" in the theory statement.
 */
static void
nsvm_l1_accel(struct svm_vcpu *vcpu, bool on)
{
	struct svm_nested *sn = &vcpu->nested;
	struct vmcb_ctrl *c01 = &sn->sn_vmcb01->ctrl;
	const uint32_t host = svm_host_features();
	const bool vls = on && svm_nested_vls != 0 &&
	    (host & NSVM_CPUID_VLS) != 0;
	const bool vgif = on && svm_nested_vgif != 0 &&
	    (host & NSVM_CPUID_VGIF) != 0;
	const uint32_t gif_intcpt = VMCB_INTCPT_STGI | VMCB_INTCPT_CLGI;
	const uint32_t vls_intcpt = VMCB_INTCPT_VMLOAD | VMCB_INTCPT_VMSAVE;

	ASSERT(!sn->sn_active);

	/* Carry the current GIF across a change in where it is kept */
	const bool gif = svm_nested_gif(vcpu);

	if (vls) {
		c01->misc_ctrl |= VIRT_VMSAVE_VMLOAD;
		c01->intercept[VMCB_CTRL2_INTCPT] &= ~vls_intcpt;
	} else {
		c01->misc_ctrl &= ~(uint64_t)VIRT_VMSAVE_VMLOAD;
		c01->intercept[VMCB_CTRL2_INTCPT] |= vls_intcpt;
	}
	if (vgif) {
		c01->v_intr_ctrl |= V_VGIF_ENABLE;
		c01->intercept[VMCB_CTRL2_INTCPT] &= ~gif_intcpt;
	} else {
		c01->v_intr_ctrl &= ~V_VGIF_ENABLE;
		c01->v_irq &= ~V_VGIF_VALUE;
		c01->intercept[VMCB_CTRL2_INTCPT] |= gif_intcpt;
	}
	sn->sn_vls = vls;
	sn->sn_vgif = vgif;
	nsvm_set_gif(vcpu, gif);
	svm_set_dirty(vcpu, 0xffffffff);
}

/*
 * Ask to be told when L1 sets its GIF, because an event is waiting for it.
 * Without virtual GIF, STGI is always intercepted.
 */
void
svm_nested_want_stgi(struct svm_vcpu *vcpu)
{
	struct svm_nested *sn = &vcpu->nested;

	if (sn->sn_vgif && !sn->sn_active) {
		svm_enable_intercept(vcpu, VMCB_CTRL2_INTCPT,
		    VMCB_INTCPT_STGI);
	}
}

void
svm_nested_efer_write(struct svm_vcpu *vcpu, uint64_t efer)
{
	struct svm_nested *sn = &vcpu->nested;
	const bool svme = (efer & EFER_SVM) != 0;

	if (!nsvm_enabled(sn) || sn->sn_active) {
		return;
	}
	if (sn->sn_svme != svme) {
		sn->sn_svme = svme;
		nsvm_l1_accel(vcpu, svme);
	}
}

/*
 * The vCPU is being reset: SVM is disabled and GIF is set.
 */
void
svm_nested_reset(struct svm_vcpu *vcpu)
{
	struct svm_nested *sn = &vcpu->nested;

	if (sn->sn_active) {
		return;
	}
	if (nsvm_enabled(sn)) {
		nsvm_l1_accel(vcpu, false);
	}
	sn->sn_svme = false;
	nsvm_set_gif(vcpu, true);
}

bool
svm_nested_rdmsr(struct svm_vcpu *vcpu, uint32_t msr, uint64_t *valp)
{
	struct svm_nested *sn = &vcpu->nested;

	if (!nsvm_enabled(sn)) {
		return (false);
	}
	switch (msr) {
	case MSR_AMD_VM_CR:
		/* SVM is neither disabled nor locked */
		*valp = 0;
		return (true);
	case MSR_AMD_VM_HSAVE_PA:
		*valp = sn->sn_hsave_pa;
		return (true);
	default:
		return (false);
	}
}

bool
svm_nested_wrmsr(struct svm_vcpu *vcpu, uint32_t msr, uint64_t val)
{
	struct svm_nested *sn = &vcpu->nested;

	if (!nsvm_enabled(sn)) {
		return (false);
	}
	switch (msr) {
	case MSR_AMD_VM_CR:
		return (true);
	case MSR_AMD_VM_HSAVE_PA:
		/*
		 * L1's host state is kept in vmcb01, so this is only stored
		 * to be read back.
		 */
		sn->sn_hsave_pa = val;
		return (true);
	default:
		return (false);
	}
}

/*
 * Replace the SVM feature leaf which userspace configured with the features
 * implemented here.  What the control plane advertises there cannot be
 * trusted to match: an L1 which finds AVIC will try to use it.
 */
void
svm_nested_cpuid(struct svm_vcpu *vcpu, uint32_t leaf, uint64_t *rax,
    uint64_t *rbx, uint64_t *rcx, uint64_t *rdx)
{
	if (!nsvm_enabled(&vcpu->nested)) {
		return;
	}
	if (leaf == 0x80000001) {
		if (svm_nested_cpuid_force != 0) {
			*rcx |= CPUID_AMD_ECX_SVM;
		}
		return;
	}
	if (leaf != 0x8000000a) {
		return;
	}

	const uint32_t host = svm_host_features();
	uint32_t edx = CPUID_AMD_EDX_NESTED_PAGING | CPUID_AMD_EDX_NRIPS;

	edx |= host & (CPUID_AMD_EDX_FLUSH_ASID | CPUID_AMD_EDX_DECODE_ASSISTS |
	    NSVM_CPUID_PAUSE_FILTER);

	*rax = 1;
	*rbx = NSVM_NASID;
	*rcx = 0;
	*rdx = edx;
}

/*
 * Check the conditions common to the SVM instructions, injecting the fault
 * hardware would raise if they are not met.
 */
static bool
nsvm_insn_ok(struct svm_vcpu *vcpu)
{
	struct svm_nested *sn = &vcpu->nested;

	ASSERT(!sn->sn_active);

	if (!nsvm_enabled(sn) || !sn->sn_svme) {
		vm_inject_ud(vcpu->vcpu);
		return (false);
	}
	if (sn->sn_vmcb01->state.cpl != 0) {
		vm_inject_gp(vcpu->vcpu);
		return (false);
	}
	return (true);
}

/*
 * VMLOAD and VMSAVE: move the state which VMRUN and #VMEXIT do not switch
 * between L1 and the VMCB at the guest-physical address in %rax.
 */
void
svm_nested_vmload(struct svm_vcpu *vcpu, bool is_save)
{
	struct vmcb_state *l1 = &vcpu->nested.sn_vmcb01->state;
	struct vmcb_state *src, *dst;
	struct vmcb *gvmcb;
	vm_page_t *vmp;

	if (!nsvm_insn_ok(vcpu)) {
		return;
	}

	const uint64_t gpa = l1->rax;
	if ((gpa & PAGEOFFSET) != 0 || (gvmcb = nsvm_hold(vcpu, gpa,
	    PROT_READ | PROT_WRITE, &vmp)) == NULL) {
		vm_inject_gp(vcpu->vcpu);
		return;
	}

	if (is_save) {
		src = l1;
		dst = &gvmcb->state;
	} else {
		src = &gvmcb->state;
		dst = l1;
	}

	dst->fs = src->fs;
	dst->gs = src->gs;
	dst->tr = src->tr;
	dst->ldt = src->ldt;
	dst->kernelgsbase = src->kernelgsbase;
	dst->star = src->star;
	dst->lstar = src->lstar;
	dst->cstar = src->cstar;
	dst->sfmask = src->sfmask;
	dst->sysenter_cs = src->sysenter_cs;
	dst->sysenter_esp = src->sysenter_esp;
	dst->sysenter_eip = src->sysenter_eip;

	(void) vmp_release(vmp);
}

void
svm_nested_stgi(struct svm_vcpu *vcpu, bool set)
{
	if (!nsvm_insn_ok(vcpu)) {
		return;
	}
	nsvm_set_gif(vcpu, set);
	if (vcpu->nested.sn_vgif) {
		/* Only intercepted on request: see svm_nested_want_stgi() */
		svm_disable_intercept(vcpu, VMCB_CTRL2_INTCPT,
		    VMCB_INTCPT_STGI);
	}
}

void
svm_nested_invlpga(struct svm_vcpu *vcpu)
{
	if (!nsvm_insn_ok(vcpu)) {
		return;
	}
	/*
	 * INVLPGA names a linear address in an L1 ASID.  The L1 ASIDs all
	 * share one host ASID per vCPU, so flush all of it.
	 */
	vcpu->nested.sn_flush_req = true;
}

/*
 * Copy the state which VMLOAD covers, and which svm_launch() therefore loads
 * from and saves to whichever VMCB it runs.
 */
static void
nsvm_copy_vmload_state(struct vmcb_state *dst, const struct vmcb_state *src)
{
	dst->fs = src->fs;
	dst->gs = src->gs;
	dst->tr = src->tr;
	dst->ldt = src->ldt;
	dst->kernelgsbase = src->kernelgsbase;
	dst->star = src->star;
	dst->lstar = src->lstar;
	dst->cstar = src->cstar;
	dst->sfmask = src->sfmask;
	dst->sysenter_cs = src->sysenter_cs;
	dst->sysenter_esp = src->sysenter_esp;
	dst->sysenter_eip = src->sysenter_eip;

	dst->dbgctl = src->dbgctl;
	dst->br_from = src->br_from;
	dst->br_to = src->br_to;
	dst->int_from = src->int_from;
	dst->int_to = src->int_to;
}

/*
 * Build the MSR permission map L2 runs with: an access is intercepted if
 * either bhyve or L1 intercepts it.
 */
static bool
nsvm_merge_msrpm(struct svm_vcpu *vcpu, const struct vmcb_ctrl *c12)
{
	struct svm_nested *sn = &vcpu->nested;
	const uint8_t *l0map = vcpu->sc->msr_bitmap;

	bcopy(l0map, sn->sn_msrpm, SVM_MSR_BITMAP_SIZE);
	if ((c12->intercept[VMCB_CTRL1_INTCPT] & VMCB_INTCPT_MSR) == 0) {
		return (true);
	}

	const uint64_t base = c12->msrpm_base_pa & PAGEMASK;
	for (size_t off = 0; off < SVM_MSR_BITMAP_SIZE; off += PAGESIZE) {
		vm_page_t *vmp;
		const uint64_t *src;
		uint64_t *dst = (uint64_t *)(sn->sn_msrpm + off);

		src = nsvm_hold(vcpu, base + off, PROT_READ, &vmp);
		if (src == NULL) {
			return (false);
		}
		for (uint_t i = 0; i < PAGESIZE / sizeof (uint64_t); i++) {
			dst[i] |= src[i];
		}
		(void) vmp_release(vmp);
	}
	return (true);
}

/*
 * VMRUN loads the bases of these segments sign-extended from bit 47.  The
 * processor does not do so for all of them when it loads vmcb02 (%es, GDTR
 * and IDTR came back as written), and L1 reads them back at #VMEXIT.
 */
static void
nsvm_canonicalize(struct vmcb_state *s)
{
	struct vmcb_segment *segs[] = {
		&s->es, &s->cs, &s->ss, &s->ds, &s->gdt, &s->idt
	};

	for (uint_t i = 0; i < sizeof (segs) / sizeof (segs[0]); i++) {
		const int64_t base = (int64_t)(segs[i]->base << 16);

		segs[i]->base = (uint64_t)(base >> 16);
	}
}

/*
 * Checks on vmcb12 which hardware would not make for us when it runs vmcb02,
 * together with the restrictions this implementation places on L1.
 */
static bool
nsvm_vmcb12_valid(const struct vmcb *v12)
{
	const struct vmcb_ctrl *c = &v12->ctrl;
	const uint32_t need = VMCB_INTCPT_INTR | VMCB_INTCPT_NMI;

	if ((c->intercept[VMCB_CTRL2_INTCPT] & VMCB_INTCPT_VMRUN) == 0 ||
	    c->asid == 0 || (v12->state.efer & EFER_SVM) == 0) {
		return (false);
	}
	/*
	 * L2 runs with CD and NW clear whatever vmcb12 holds (sn_cr0_hidden),
	 * so the processor never sees this combination to reject it.
	 */
	if ((v12->state.cr0 & (CR0_CD | CR0_NW)) == CR0_NW) {
		return (false);
	}
	if ((c->np_ctrl & ~(uint64_t)NP_ENABLE) != 0 ||
	    (c->v_intr_ctrl & V_AVIC_ENABLE) != 0) {
		return (false);
	}
	/* See "Interrupts" in the theory statement */
	if ((c->intercept[VMCB_CTRL1_INTCPT] & need) != need ||
	    (c->v_intr_ctrl & V_INTR_MASKING) == 0) {
		return (false);
	}
	return (true);
}

/*
 * VMRUN: begin running L2 from the VMCB at the guest-physical address in
 * %rax.  The caller advances L1's %rip past the instruction, which is where
 * L1 resumes at the eventual #VMEXIT.
 */
void
svm_nested_vmrun(struct svm_vcpu *vcpu)
{
	struct svm_nested *sn = &vcpu->nested;
	struct vmcb *v01 = sn->sn_vmcb01, *v02 = sn->sn_vmcb02, *v12;
	vm_page_t *vmp;

	if (!nsvm_insn_ok(vcpu)) {
		return;
	}

	const uint64_t gpa = v01->state.rax;
	if ((gpa & PAGEOFFSET) != 0 || (v12 = nsvm_hold(vcpu, gpa,
	    PROT_READ | PROT_WRITE, &vmp)) == NULL) {
		vm_inject_gp(vcpu->vcpu);
		return;
	}

	const struct vmcb_ctrl *c12 = &v12->ctrl;
	const struct vmcb_state *s12 = &v12->state;

	if (!nsvm_vmcb12_valid(v12) || !nsvm_merge_msrpm(vcpu, c12)) {
		/* A failed VMRUN is a #VMEXIT, which also clears GIF */
		v12->ctrl.exitcode = VMCB_EXIT_INVALID;
		v12->ctrl.exitinfo1 = 0;
		v12->ctrl.exitinfo2 = 0;
		v12->ctrl.exitintinfo = 0;
		(void) vmp_release(vmp);
		nsvm_set_gif(vcpu, false);
		DTRACE_PROBE2(nsvm__vmrun__invalid, int, vcpu->vcpuid,
		    uint64_t, gpa);
		return;
	}

	if (sn->sn_maxphyaddr == 0) {
		uint64_t rax = 0x80000008, rbx = 0, rcx = 0, rdx = 0;

		vcpu_emulate_cpuid(vcpu->vcpu, &rax, &rbx, &rcx, &rdx);
		sn->sn_maxphyaddr = MIN(MAX(rax & 0xff, 36), 52);
	}

	/*
	 * Decide what L1 is asking to have flushed, both of the shadow table
	 * and of the host ASID L2 runs under.
	 */
	const bool npt = (c12->np_ctrl & NP_ENABLE) != 0;
	const uint64_t ncr3 = npt ? (c12->n_cr3 & NPT_ADDR_MASK) : UINT64_MAX;
	const bool flush = c12->tlb_ctrl != VMCB_TLB_FLUSH_NOTHING ||
	    c12->asid != sn->sn_last_asid || ncr3 != sn->sn_last_ncr3;

	if (npt) {
		if (ncr3 != sn->sn_shadow_ncr3) {
			nsvm_shadow_zap(vcpu, NZ_L1_NCR3);
			sn->sn_shadow_ncr3 = ncr3;
		} else if (flush) {
			nsvm_shadow_zap(vcpu, NZ_L1_FLUSH);
		}
	}
	if (flush) {
		sn->sn_flush_req = true;
	}
	sn->sn_last_asid = c12->asid;
	sn->sn_last_ncr3 = ncr3;
	sn->sn_npt = npt;

	/* Controls consulted when L2 exits */
	for (uint_t i = 0; i < 5; i++) {
		sn->sn_intercept[i] = c12->intercept[i];
	}
	sn->sn_intercept[5] = c12->_pad1[0];
	sn->sn_iopm_gpa = c12->iopm_base_pa & PAGEMASK;
	sn->sn_msrpm_gpa = c12->msrpm_base_pa & PAGEMASK;
	sn->sn_tsc_offset = c12->tsc_offset;
	sn->sn_cr0_hidden = s12->cr0 & NSVM_CR0_HIDDEN;
	sn->sn_hif = (v01->state.rflags & PSL_I) != 0;
	sn->sn_vmcb12_gpa = gpa;
	sn->sn_l1_eventinj = c12->eventinj;
	sn->sn_l1_nrip = c12->nrip;

	/*
	 * vmcb02 controls.  Intercepts are the union of L1's and bhyve's,
	 * without those bhyve uses only to track L1's own %cr0 shadow,
	 * interrupt window and NMI blocking.
	 */
	struct vmcb_ctrl *c02 = &v02->ctrl;
	const uint32_t *i01 = v01->ctrl.intercept;

	bzero(c02, sizeof (*c02));
	c02->intercept[VMCB_CR_INTCPT] = c12->intercept[VMCB_CR_INTCPT] |
	    (i01[VMCB_CR_INTCPT] & ~(uint32_t)(BIT(0) | BIT(16)));
	c02->intercept[VMCB_DR_INTCPT] = c12->intercept[VMCB_DR_INTCPT] |
	    i01[VMCB_DR_INTCPT];
	c02->intercept[VMCB_EXC_INTCPT] = c12->intercept[VMCB_EXC_INTCPT] |
	    i01[VMCB_EXC_INTCPT];
	c02->intercept[VMCB_CTRL1_INTCPT] = c12->intercept[VMCB_CTRL1_INTCPT] |
	    (i01[VMCB_CTRL1_INTCPT] & ~(uint32_t)(VMCB_INTCPT_VINTR |
	    VMCB_INTCPT_CR0_WRITE | VMCB_INTCPT_IRET));
	c02->intercept[VMCB_CTRL2_INTCPT] = c12->intercept[VMCB_CTRL2_INTCPT] |
	    i01[VMCB_CTRL2_INTCPT] | NSVM_L2_INSN_INTCPT;
	c02->_pad1[0] = c12->_pad1[0];

	c02->pause_ctrl = c12->pause_ctrl;
	c02->iopm_base_pa = v01->ctrl.iopm_base_pa;
	c02->msrpm_base_pa = vtophys(sn->sn_msrpm);
	c02->v_tpr = c12->v_tpr;
	c02->v_irq = c12->v_irq & V_IRQ;
	c02->v_intr_prio = c12->v_intr_prio;
	c02->v_intr_ctrl = V_INTR_MASKING;
	c02->v_intr_vector = c12->v_intr_vector;
	c02->intr_shadow = c12->intr_shadow & VIRTUAL_INTR_SHADOW;
	c02->np_ctrl = NP_ENABLE;
	c02->n_cr3 = npt ? sn->sn_shadow_root_pa : v01->ctrl.n_cr3;
	c02->eventinj = c12->eventinj;
	c02->misc_ctrl = v01->ctrl.misc_ctrl & LBR_VIRT_ENABLE;
	c02->nrip = c12->nrip;

	/* vmcb02 state */
	struct vmcb_state *s02 = &v02->state;

	s02->es = s12->es;
	s02->cs = s12->cs;
	s02->ss = s12->ss;
	s02->ds = s12->ds;
	s02->gdt = s12->gdt;
	s02->idt = s12->idt;
	s02->cpl = s12->cpl;
	s02->efer = s12->efer | EFER_SVM;
	s02->cr4 = s12->cr4;
	s02->cr3 = s12->cr3;
	s02->cr2 = s12->cr2;
	s02->cr0 = s12->cr0 & ~(uint64_t)NSVM_CR0_HIDDEN;
	s02->dr7 = s12->dr7;
	s02->dr6 = s12->dr6;
	s02->rflags = s12->rflags;
	s02->rip = s12->rip;
	s02->rsp = s12->rsp;
	s02->rax = s12->rax;
	/*
	 * S_CET, SSP and ISST_ADDR, which struct vmcb_state does not name.
	 * They are L2's own, and the processor checks S_CET at entry.
	 */
	bcopy(s12->_pad5, s02->_pad5, sizeof (s02->_pad5));
	nsvm_canonicalize(s02);
	/* Without nested paging L2 shares L1's PAT */
	s02->g_pat = npt ? s12->g_pat : v01->state.g_pat;
	nsvm_copy_vmload_state(s02, &v01->state);

	(void) vmp_release(vmp);

	vcpu->vmcb = v02;
	vcpu->vmcb_pa = sn->sn_vmcb02_pa;
	nsvm_set_gif(vcpu, true);
	sn->sn_active = true;
	svm_set_dirty(vcpu, 0xffffffff);
	svm_apply_tsc_adjust(vcpu);

	DTRACE_PROBE3(nsvm__vmrun, int, vcpu->vcpuid, uint64_t, gpa,
	    uint64_t, s02->rip);
}

/*
 * #VMEXIT from L2 to L1.
 *
 * `hw` says whether `code` is an exit the processor just took from vmcb02,
 * as opposed to one synthesized while the vCPU was out of guest context.
 */
static void
nsvm_vmexit(struct svm_vcpu *vcpu, uint64_t code, uint64_t info1,
    uint64_t info2, bool hw)
{
	struct svm_nested *sn = &vcpu->nested;
	struct vmcb *v01 = sn->sn_vmcb01, *v02 = sn->sn_vmcb02, *v12;
	struct vmcb_ctrl *c02 = &v02->ctrl;
	struct vmcb_state *s02 = &v02->state;
	vm_page_t *vmp;

	ASSERT(sn->sn_active);

	/*
	 * Find any event which was being delivered to L2, or was waiting to
	 * be, so that L1 can inject it again.
	 */
	uint64_t intinfo = hw ? c02->exitintinfo : 0;
	if (!VMCB_EXITINTINFO_VALID(intinfo)) {
		/*
		 * After an exit the processor took, EVENTINJ is only still
		 * valid if the entry itself failed, and a failed entry
		 * reports no interrupted event.
		 */
		if (!hw && (c02->eventinj & VMCB_EVENTINJ_VALID) != 0) {
			intinfo = c02->eventinj;
		} else if (!vm_entry_intinfo(vcpu->vcpu, &intinfo)) {
			intinfo = 0;
		}
	}
	c02->eventinj = 0;

	v12 = nsvm_hold(vcpu, sn->sn_vmcb12_gpa, PROT_READ | PROT_WRITE, &vmp);
	if (v12 != NULL) {
		struct vmcb_ctrl *c12 = &v12->ctrl;
		struct vmcb_state *s12 = &v12->state;

		s12->es = s02->es;
		s12->cs = s02->cs;
		s12->ss = s02->ss;
		s12->ds = s02->ds;
		s12->gdt = s02->gdt;
		s12->idt = s02->idt;
		s12->cpl = s02->cpl;
		s12->efer = s02->efer;
		s12->cr4 = s02->cr4;
		s12->cr3 = s02->cr3;
		s12->cr2 = s02->cr2;
		s12->cr0 = s02->cr0 | sn->sn_cr0_hidden;
		s12->dr7 = s02->dr7;
		s12->dr6 = s02->dr6;
		s12->rflags = s02->rflags;
		s12->rip = s02->rip;
		s12->rsp = s02->rsp;
		s12->rax = s02->rax;
		bcopy(s02->_pad5, s12->_pad5, sizeof (s12->_pad5));
		if (sn->sn_npt) {
			s12->g_pat = s02->g_pat;
		}

		c12->exitcode = code;
		c12->exitinfo1 = info1;
		c12->exitinfo2 = info2;
		c12->exitintinfo = intinfo;
		c12->nrip = hw ? c02->nrip : 0;
		c12->inst_len = hw ? c02->inst_len : 0;
		bcopy(c02->inst_bytes, c12->inst_bytes,
		    sizeof (c12->inst_bytes));
		c12->intr_shadow = c02->intr_shadow;
		c12->v_tpr = c02->v_tpr;
		c12->v_irq = (c12->v_irq & ~V_IRQ) | (c02->v_irq & V_IRQ);
		c12->eventinj &= ~(uint64_t)VMCB_EVENTINJ_VALID;

		(void) vmp_release(vmp);
	} else {
		/*
		 * L1 took away the memory its VMCB lived in while L2 was
		 * running.  There is nowhere to deliver the exit.
		 */
		(void) vm_suspend(vcpu->sc->vm, VM_SUSPEND_TRIPLEFAULT,
		    vcpu->vcpuid);
	}

	/*
	 * Restore L1.  vmcb01 already holds its state as of the VMRUN, with
	 * %rip past the instruction; only what #VMEXIT changes and what L2
	 * shares with L1 need attention.
	 */
	nsvm_copy_vmload_state(&v01->state, s02);
	v01->state.cr2 = s02->cr2;
	v01->state.dr7 = DBREG_DR7_RESERVED1;
	/* L1 may have run VMRUN in the shadow of an STI */
	v01->ctrl.intr_shadow = 0;

	vcpu->vmcb = v01;
	vcpu->vmcb_pa = sn->sn_vmcb01_pa;
	sn->sn_active = false;
	nsvm_set_gif(vcpu, false);
	svm_set_dirty(vcpu, 0xffffffff);
	svm_apply_tsc_adjust(vcpu);

	DTRACE_PROBE4(nsvm__vmexit, int, vcpu->vcpuid, uint64_t, code,
	    uint64_t, info1, uint64_t, info2);
}

/*
 * Did L1 ask to intercept the event behind this exit code?  Exit codes are
 * laid out to match the intercept vectors.
 */
static bool
nsvm_intercepted(const struct svm_nested *sn, uint64_t code)
{
	const uint32_t *i = sn->sn_intercept;

	if (code <= 0x0f) {
		return ((i[VMCB_CR_INTCPT] & BIT((code))) != 0);
	} else if (code <= 0x1f) {
		return ((i[VMCB_CR_INTCPT] & BIT((16 + code - 0x10))) != 0);
	} else if (code <= 0x2f) {
		return ((i[VMCB_DR_INTCPT] & BIT((code - 0x20))) != 0);
	} else if (code <= 0x3f) {
		return ((i[VMCB_DR_INTCPT] & BIT((16 + code - 0x30))) != 0);
	} else if (code <= 0x5f) {
		return ((i[VMCB_EXC_INTCPT] & BIT((code - 0x40))) != 0);
	} else if (code <= 0x7f) {
		return ((i[VMCB_CTRL1_INTCPT] & BIT((code - 0x60))) != 0);
	} else if (code <= 0x9f) {
		return ((i[VMCB_CTRL2_INTCPT] & BIT((code - 0x80))) != 0);
	} else if (code <= 0xbf) {
		return ((i[5] & BIT((code - 0xa0))) != 0);
	}
	/* Nothing bhyve would know how to handle for L2 */
	return (true);
}

static bool
nsvm_io_intercepted(struct svm_vcpu *vcpu, uint64_t info1)
{
	const struct svm_nested *sn = &vcpu->nested;
	const uint_t port = (info1 >> 16) & 0xffff;
	const uint_t bytes = MAX((info1 >> 4) & 0x7, 1);

	if ((sn->sn_intercept[VMCB_CTRL1_INTCPT] & VMCB_INTCPT_IO) == 0) {
		return (false);
	}
	for (uint_t p = port; p < port + bytes; p++) {
		uint8_t val;

		if (!nsvm_read_u8(vcpu, sn->sn_iopm_gpa + p / 8, &val) ||
		    (val & (1 << (p % 8))) != 0) {
			return (true);
		}
	}
	return (false);
}

static bool
nsvm_msr_intercepted(struct svm_vcpu *vcpu, bool is_wrmsr)
{
	const struct svm_nested *sn = &vcpu->nested;
	const uint32_t msr = svm_get_guest_regctx(vcpu)->sctx_rcx;
	int index, bit;
	uint8_t val;

	if ((sn->sn_intercept[VMCB_CTRL1_INTCPT] & VMCB_INTCPT_MSR) == 0) {
		return (false);
	}
	/* MSRs outside the ranges the map covers are always intercepted */
	if (svm_msr_index(msr, &index, &bit) != 0) {
		return (true);
	}
	if (!nsvm_read_u8(vcpu, sn->sn_msrpm_gpa + index, &val)) {
		return (true);
	}
	return ((val & ((is_wrmsr ? 2 : 1) << bit)) != 0);
}

/*
 * An exit which is being absorbed cut short the delivery of a software
 * interrupt, #BP or #OF.  When L2's own instruction raised it, L2 is still at
 * that instruction and raises it again.  When L1 injected it there may be no
 * such instruction, so it is injected again here, with the return address L1
 * supplied: the processor leaves nRIP at zero for an exit like this one.
 */
static void
nsvm_replay_soft_event(struct svm_vcpu *vcpu)
{
	struct svm_nested *sn = &vcpu->nested;
	struct vmcb_ctrl *c02 = &sn->sn_vmcb02->ctrl;
	const uint64_t info = c02->exitintinfo;

	if (!svm_nested_event_restarts(info) ||
	    (sn->sn_l1_eventinj & VMCB_EVENTINJ_VALID) == 0 ||
	    ((info ^ sn->sn_l1_eventinj) & 0x7ff) != 0) {
		return;
	}
	c02->eventinj = info;
	c02->nrip = sn->sn_l1_nrip;
}

/*
 * Dispose of a #VMEXIT which the processor took while running L2.
 */
svm_nested_disp_t
svm_nested_exit(struct svm_vcpu *vcpu, struct vm_exit *vmexit)
{
	struct svm_nested *sn = &vcpu->nested;
	const struct vmcb_ctrl *c02 = &sn->sn_vmcb02->ctrl;
	const uint64_t code = c02->exitcode;
	const uint64_t info1 = c02->exitinfo1;
	const uint64_t info2 = c02->exitinfo2;
	uint64_t rinfo = 0;
	bool reflect;

	ASSERT(sn->sn_active);

	/* An exit with nothing in EXITINTINFO means L1's event was delivered */
	if (!VMCB_EXITINTINFO_VALID(c02->exitintinfo)) {
		sn->sn_l1_eventinj = 0;
	}

	switch (code) {
	case VMCB_EXIT_INTR:
	case VMCB_EXIT_NMI:
	case VMCB_EXIT_SMI:
	case VMCB_EXIT_INIT:
	case VMCB_EXIT_EXCP0 + IDT_MC:
		/*
		 * Events for the host.  L1's own interrupts are delivered by
		 * svm_nested_entry().
		 */
		return (SND_PASS);
	case VMCB_EXIT_NPF:
		if (!sn->sn_npt) {
			/* L2 is running on bhyve's table for L1 */
			return (SND_PASS);
		}
		switch (nsvm_shadow_fill(vcpu, info2, info1, &rinfo)) {
		case NF_RETRY:
			nsvm_replay_soft_event(vcpu);
			return (SND_HANDLED);
		case NF_REFLECT:
			nsvm_vmexit(vcpu, code, rinfo, info2, true);
			return (SND_HANDLED);
		case NF_FATAL:
		default:
			vmexit->exitcode = VM_EXITCODE_SVM;
			vmexit->u.svm.exitcode = code;
			vmexit->u.svm.exitinfo1 = info1;
			vmexit->u.svm.exitinfo2 = info2;
			return (SND_FATAL);
		}
	case VMCB_EXIT_IO:
		reflect = nsvm_io_intercepted(vcpu, info1);
		break;
	case VMCB_EXIT_MSR:
		reflect = nsvm_msr_intercepted(vcpu, info1 != 0);
		break;
	default:
		/* This includes VMCB_EXIT_INVALID */
		reflect = nsvm_intercepted(sn, code);
		break;
	}

	if (!reflect) {
		return (SND_PASS);
	}
	nsvm_vmexit(vcpu, code, info1, info2, true);
	return (SND_HANDLED);
}

/*
 * Is something pending for L1 which must take the vCPU out of L2?
 */
static bool
nsvm_l1_event_pending(struct svm_vcpu *vcpu, uint64_t *codep)
{
	struct svm_nested *sn = &vcpu->nested;
	int vector;

	if (vcpu_run_state_pending(vcpu->vcpu)) {
		/*
		 * INIT or SIPI.  These are processed by resetting register
		 * state, which must be L1's.
		 */
		*codep = VMCB_EXIT_INIT;
		return (true);
	}
	if (vm_nmi_pending(vcpu->vcpu)) {
		*codep = VMCB_EXIT_NMI;
		return (true);
	}
	if (sn->sn_hif && (vm_extint_pending(vcpu->vcpu) ||
	    vlapic_pending_intr(vm_lapic(vcpu->vcpu), &vector))) {
		*codep = VMCB_EXIT_INTR;
		return (true);
	}
	return (false);
}

/*
 * Prepare to enter L2.  Called with interrupts enabled.  Returns true if the
 * vCPU was instead taken back to L1, in which case the caller starts over.
 */
bool
svm_nested_entry(struct svm_vcpu *vcpu)
{
	struct svm_nested *sn = &vcpu->nested;
	struct vmcb_ctrl *c02 = &sn->sn_vmcb02->ctrl;
	uint64_t code, intinfo;

	ASSERT(sn->sn_active);

	/*
	 * VMRUN delivers an event which L1 asked to have injected before the
	 * processor recognizes anything pending for L1.  Hypervisors depend on
	 * that order: to inject one event and get control straight back, they
	 * arrange for an interrupt to be pending and then execute VMRUN.
	 * Taking the exit first would hand the event back undelivered, and L1
	 * would try the same thing again without end.  So when an injection
	 * is waiting, L2 is entered, and svm_nested_entry_recheck() arranges
	 * for the processor to leave again once the event has been delivered.
	 */
	if (nsvm_l1_event_pending(vcpu, &code) && (code == VMCB_EXIT_INIT ||
	    (c02->eventinj & VMCB_EVENTINJ_VALID) == 0)) {
		nsvm_vmexit(vcpu, code, 0, 0, false);
		return (true);
	}

	/*
	 * Events bhyve holds for L2: one whose delivery an exit interrupted,
	 * or an exception raised while emulating on L2's behalf.
	 */
	if ((c02->eventinj & VMCB_EVENTINJ_VALID) == 0 &&
	    vm_entry_intinfo(vcpu->vcpu, &intinfo)) {
		svm_inject_event(c02, intinfo);
	}

	if (sn->sn_npt) {
		const uint64_t gen =
		    vmspace_table_gen(vm_get_vmspace(vcpu->sc->vm));

		if (sn->sn_shadow_l0gen != gen) {
			nsvm_shadow_zap(vcpu, NZ_L0_GEN);
			sn->sn_shadow_l0gen = gen;
		}
	}
	return (false);
}

/*
 * Called with interrupts disabled, immediately before entering L2, to catch
 * what became pending after svm_nested_entry() looked.  From here on, a
 * notification for this vCPU arrives as a host interrupt and forces an exit.
 */
bool
svm_nested_entry_recheck(struct svm_vcpu *vcpu)
{
	const struct vmcb_ctrl *c02 = &vcpu->nested.sn_vmcb02->ctrl;
	uint64_t code;

	if (!nsvm_l1_event_pending(vcpu, &code)) {
		return (false);
	}
	if (code != VMCB_EXIT_INIT &&
	    (c02->eventinj & VMCB_EVENTINJ_VALID) != 0) {
		/*
		 * See svm_nested_entry().  A self-IPI stays pending until the
		 * GIF is set by VMRUN, at which point the injected event has
		 * been delivered and the host interrupt forces an exit.
		 */
		poke_cpu(CPU->cpu_id);
		return (false);
	}
	return (true);
}

/*
 * Has bhyve's table for L1 changed since the shadow table was last brought
 * up to date?  Called with interrupts disabled, where it cannot be emptied.
 */
bool
svm_nested_table_stale(struct svm_vcpu *vcpu, uint64_t nptgen)
{
	const struct svm_nested *sn = &vcpu->nested;

	return (sn->sn_active && sn->sn_npt && sn->sn_shadow_l0gen != nptgen);
}
