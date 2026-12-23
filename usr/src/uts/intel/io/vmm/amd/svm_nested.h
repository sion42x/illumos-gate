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

#ifndef _SVM_NESTED_H_
#define	_SVM_NESTED_H_

#include <sys/hma.h>

struct svm_vcpu;
struct svm_softc;
struct vm_exit;
struct vmcb;

/*
 * Result of offering a #VMEXIT taken while the vCPU was running its nested
 * guest (L2) to the nested SVM code.
 */
typedef enum svm_nested_disp {
	/*
	 * The exit was consumed: either it was reflected to L1 (the vCPU is
	 * now back in L1 context) or it was resolved on behalf of L2 (such as
	 * a shadow nested page table fill).  The vCPU can be resumed.
	 */
	SND_HANDLED,
	/*
	 * L1 did not ask for this exit, so svm_vmexit() must process it
	 * against the current (L2) VMCB as it would for L1.
	 */
	SND_PASS,
	/*
	 * The exit cannot be resolved.  The vm_exit has been filled in and the
	 * vCPU must return to userspace.
	 */
	SND_FATAL,
} svm_nested_disp_t;

/* One page table page belonging to a shadow nested page table */
typedef struct svm_nested_ptp {
	struct svm_nested_ptp	*snp_next;
	uint64_t		*snp_va;
} svm_nested_ptp_t;

/*
 * Per-vCPU nested virtualization state.  See the theory statement in
 * svm_nested.c.
 */
struct svm_nested {
	/* L1 has set EFER.SVME */
	bool		sn_svme;
	/*
	 * L1's global interrupt flag, when it is tracked in software.  Use
	 * svm_nested_gif() to read it: with sn_vgif the processor keeps it in
	 * vmcb01 instead.
	 */
	bool		sn_gif;
	/* vmcb01 has virtual GIF enabled: STGI and CLGI run without exiting */
	bool		sn_vgif;
	/* vmcb01 has virtual VMLOAD/VMSAVE enabled */
	bool		sn_vls;
	/* The vCPU is running L2: svm_vcpu`vmcb refers to sn_vmcb02 */
	bool		sn_active;
	/* L1's RFLAGS.IF when it executed VMRUN ("host IF") */
	bool		sn_hif;
	/* L1 enabled nested paging for L2, so L2 runs on the shadow table */
	bool		sn_npt;
	/* Flush the host ASID used for L2 at the next entry */
	bool		sn_flush_req;

	uint64_t	sn_hsave_pa;	/* L1's VM_HSAVE_PA MSR */
	uint64_t	sn_vmcb12_gpa;	/* L1 GPA of the VMCB L1 ran */
	/*
	 * The event L1 asked VMRUN to inject and the nRIP it supplied, until
	 * the event has been delivered.  See nsvm_replay_soft_event().
	 */
	uint64_t	sn_l1_eventinj;
	uint64_t	sn_l1_nrip;

	/* Hardware VMCB used to run L2, and the L0 view of L1's VMCB */
	struct vmcb	*sn_vmcb02;
	uint64_t	sn_vmcb02_pa;
	struct vmcb	*sn_vmcb01;
	uint64_t	sn_vmcb01_pa;

	/* Controls cached from vmcb12 at VMRUN, consulted at each L2 exit */
	uint32_t	sn_intercept[6];
	uint64_t	sn_iopm_gpa;
	uint64_t	sn_msrpm_gpa;
	uint64_t	sn_tsc_offset;
	/* %cr0 CD and NW as L1 set them; L2 runs with both clear */
	uint64_t	sn_cr0_hidden;

	/* L1 controls for which the L2 host ASID contents are valid */
	uint32_t	sn_last_asid;
	uint64_t	sn_last_ncr3;

	/* MSR permission map for L2: L0's map OR-ed with L1's */
	uint8_t		*sn_msrpm;

	/* Host ASID under which L2 runs on this vCPU */
	hma_svm_asid_t	sn_hma_asid;
	/* bhyve table generation as of L2's last entry */
	uint64_t	sn_nptgen;

	/*
	 * Shadow nested page table: L2 GPA to host PA, for the L1 nested page
	 * table rooted at sn_shadow_ncr3.
	 */
	uint64_t	*sn_shadow_root;
	uint64_t	sn_shadow_root_pa;
	uint64_t	sn_shadow_ncr3;
	uint64_t	sn_shadow_l0gen;
	svm_nested_ptp_t *sn_shadow_pages;
	uint_t		sn_shadow_npages;

	/* Width of an L1 physical address, for reserved-bit checks */
	uint8_t		sn_maxphyaddr;
};

extern int svm_nested;

void svm_nested_vcpu_init(struct svm_vcpu *);
void svm_nested_vcpu_cleanup(struct svm_vcpu *);

void svm_nested_efer_write(struct svm_vcpu *, uint64_t);
void svm_nested_reset(struct svm_vcpu *);
bool svm_nested_gif(struct svm_vcpu *);
void svm_nested_want_stgi(struct svm_vcpu *);
bool svm_nested_rdmsr(struct svm_vcpu *, uint32_t, uint64_t *);
bool svm_nested_wrmsr(struct svm_vcpu *, uint32_t, uint64_t);
void svm_nested_cpuid(struct svm_vcpu *, uint32_t, uint64_t *, uint64_t *,
    uint64_t *, uint64_t *);

/* Emulation of the SVM instructions when executed by L1 */
void svm_nested_vmrun(struct svm_vcpu *);
void svm_nested_vmload(struct svm_vcpu *, bool);
void svm_nested_stgi(struct svm_vcpu *, bool);
void svm_nested_invlpga(struct svm_vcpu *);

svm_nested_disp_t svm_nested_exit(struct svm_vcpu *, struct vm_exit *);
bool svm_nested_entry(struct svm_vcpu *);
bool svm_nested_entry_recheck(struct svm_vcpu *);
bool svm_nested_table_stale(struct svm_vcpu *, uint64_t);

/*
 * Was the event described by this EXITINTINFO raised by an instruction (INT n,
 * INT3 or INTO) which the guest will simply execute again?  Injecting such an
 * event needs the address of the following instruction, which an exit taken
 * part way through its delivery does not provide.
 */
static inline bool
svm_nested_event_restarts(uint64_t intinfo)
{
	const uint64_t type = intinfo & (0x7 << 8);
	const uint8_t vector = intinfo & 0xff;

	if ((intinfo & (1UL << 31)) == 0) {
		return (false);
	}
	return (type == (4 << 8) ||
	    (type == (3 << 8) && (vector == 3 || vector == 4)));
}

static inline bool
svm_nested_active(const struct svm_nested *sn)
{
	return (sn->sn_active);
}

#endif /* _SVM_NESTED_H_ */
