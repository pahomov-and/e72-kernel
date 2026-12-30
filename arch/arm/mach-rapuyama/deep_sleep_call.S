/* SPDX-License-Identifier: GPL-2.0 */
/*
 * rapuyama_sleep_call(struct sleep_call *c): call c->fn(c->a0, c->a1) in the firmware's guest
 * context (Symbian's L1, context ID, PRRR/NMRR, SCTLR, the parked ISASW stack), as
 * rapuyama_swd_call does for the pet, and come back to Linux's. Runs at its physical address
 * (identity mapped in both tables, deep_sleep.c), c is the physical address of the struct.
 * Meanwhile VBAR points at rapuyama_sleep_vectors (SCTLR.V clear): an exception in the guest
 * context leaves a mark and stops instead of jumping into Symbian's absent vectors.
 * Offsets: struct sleep_call and the marks (MARK_*) in deep_sleep.c.
 */
#include <linux/linkage.h>

#define MARKS		0x17fec800	/* identity mapped, strongly ordered, in the guest table too */
#define FC		0x20033350	/* 32768 Hz counter; MMU off at the resume entry */
#define L2		0x20500000	/* L220: +0x100 control, +0x104 aux, +0x730 sync, +0x77c invalidate by way */
#define CGC		0x20033000
#define SECB		0x20033400	/* 5 secondary interrupt banks, 0x40 apart: +8 pending, +0xc enabled */
#define MODEM_ST	0x20040280

	.text
	.balign 4096
ENTRY(rapuyama_sleep_call)
	push	{r4-r11, lr}
	mov	r4, r0
	mrs	r0, cpsr
	str	r0, [r4, #28]
	cpsid	if
	mrc	p15, 0, r0, c1, c0, 0
	str	r0, [r4, #32]
	mrc	p15, 0, r0, c2, c0, 0
	str	r0, [r4, #0]
	mrc	p15, 0, r0, c2, c0, 2
	str	r0, [r4, #4]
	mrc	p15, 0, r0, c3, c0, 0
	str	r0, [r4, #8]
	mrc	p15, 0, r0, c13, c0, 1
	str	r0, [r4, #12]
	mrc	p15, 0, r0, c10, c2, 0
	str	r0, [r4, #16]
	mrc	p15, 0, r0, c10, c2, 1
	str	r0, [r4, #20]
	mrc	p15, 0, r0, c12, c0, 0
	str	r0, [r4, #96]
	mrc	p15, 0, r0, c2, c0, 1
	str	r0, [r4, #104]			@ TTBR1
	mrc	p15, 0, r0, c1, c0, 1
	str	r0, [r4, #108]			@ AUX (read only here)
	mrc	p15, 0, r0, c1, c0, 2
	str	r0, [r4, #112]			@ CPACR
	mrc	p15, 0, r0, c13, c0, 2
	str	r0, [r4, #116]
	mrc	p15, 0, r0, c13, c0, 3
	str	r0, [r4, #120]
	mrc	p15, 0, r0, c13, c0, 4
	str	r0, [r4, #124]
	str	sp, [r4, #24]
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 4
	mvn	r0, #0
	mcr	p15, 0, r0, c3, c0, 0		@ all domains manager, as the pet
	ldr	r0, [r4, #44]
	mcr	p15, 0, r0, c10, c2, 0
	ldr	r0, [r4, #48]
	mcr	p15, 0, r0, c10, c2, 1
	ldr	r0, [r4, #40]
	mcr	p15, 0, r0, c13, c0, 1
	ldr	r0, [r4, #100]
	mcr	p15, 0, r0, c12, c0, 0		@ VBAR: the vectors below
	mov	r0, #0
	mcr	p15, 0, r0, c2, c0, 2
	ldr	r0, [r4, #36]
	mcr	p15, 0, r0, c2, c0, 0
	ldr	r0, [r4, #56]
	mcr	p15, 0, r0, c1, c0, 0
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 4
	mcr	p15, 0, r0, c8, c7, 0
	mcr	p15, 0, r0, c7, c5, 6
	mcr	p15, 0, r0, c7, c10, 4
	mcr	p15, 0, r0, c7, c5, 4
	ldr	sp, [r4, #52]
	mov	r0, #1
	str	r0, [r4, #76]			@ stage 1: in the guest context
	ldr	r0, [r4, #64]
	ldr	r1, [r4, #68]
	ldr	r3, [r4, #60]
	blx	r3
	str	r0, [r4, #72]
	mov	r0, #2
	str	r0, [r4, #76]			@ stage 2: the call returned
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 4
	ldr	r0, [r4, #8]
	mcr	p15, 0, r0, c3, c0, 0
	ldr	r0, [r4, #16]
	mcr	p15, 0, r0, c10, c2, 0
	ldr	r0, [r4, #20]
	mcr	p15, 0, r0, c10, c2, 1
	ldr	r0, [r4, #12]
	mcr	p15, 0, r0, c13, c0, 1
	ldr	r0, [r4, #96]
	mcr	p15, 0, r0, c12, c0, 0
	ldr	r0, [r4, #4]
	mcr	p15, 0, r0, c2, c0, 2
	ldr	r0, [r4, #0]
	mcr	p15, 0, r0, c2, c0, 0
	ldr	r0, [r4, #32]
	mcr	p15, 0, r0, c1, c0, 0
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 4
	mcr	p15, 0, r0, c8, c7, 0
	mcr	p15, 0, r0, c7, c5, 6
	mcr	p15, 0, r0, c7, c10, 4
	mcr	p15, 0, r0, c7, c5, 4
	ldr	sp, [r4, #24]
	ldr	r0, [r4, #28]
	msr	cpsr_c, r0
	pop	{r4-r11, pc}
ENDPROC(rapuyama_sleep_call)

/* the resume address handed to the secure world: the MMU is off here. Marks, then cpu_resume */
ENTRY(rapuyama_sleep_resume)
	ldr	r6, =MARKS
	str	r0, [r6, #0x18]
	str	r1, [r6, #0x1c]
	str	r2, [r6, #0x20]
	str	r3, [r6, #0x24]
	str	r4, [r6, #0x28]
	str	r5, [r6, #0x2c]
	mrc	p15, 0, r7, c1, c0, 0
	str	r7, [r6, #0x10]
	mrs	r7, cpsr
	str	r7, [r6, #0x14]
	ldr	r7, =FC
	ldr	r7, [r7]
	str	r7, [r6, #0x0c]
	ldr	r7, [r6, #0x60]
	orr	r7, r7, #4
	str	r7, [r6, #0x60]
	ldr	r8, =L2
	ldr	r7, [r8, #0x100]		@ L2 control and aux as found
	str	r7, [r6, #0x64]
	ldr	r7, [r8, #0x104]
	str	r7, [r6, #0x68]
	ldr	r7, [r6, #0x70]			@ "inv": invalidate every L2 way first
	ldr	r9, =0x1ab2
	cmp	r7, r9
	bne	2f
	ldr	r7, =0xffff
	str	r7, [r8, #0x77c]
	ldr	r9, =0x1000000
1:	ldr	r7, [r8, #0x77c]
	cmp	r7, #0
	beq	3f
	subs	r9, r9, #1
	bne	1b
3:	str	r7, [r6, #0x74]			@ what was left (0: done)
	ldr	r7, [r6, #0x60]
	orr	r7, r7, #0x20
	str	r7, [r6, #0x60]
2:	ldr	r8, =SECB			@ secondary interrupt banks as found: pending, enabled (5 x 2)
	add	r9, r6, #0x11c
	mov	r10, #5
9:	ldr	r7, [r8, #8]
	str	r7, [r9], #4
	ldr	r7, [r8, #0xc]
	str	r7, [r9], #4
	add	r8, r8, #0x40
	subs	r10, r10, #1
	bne	9b
	ldr	r8, =MODEM_ST			@ the modem link's status (bit 0x1000: line 30)
	ldr	r7, [r8]
	str	r7, [r9]
	ldr	r8, =CGC			@ the clock state as found
	ldr	r7, [r8, #0xa0]
	str	r7, [r6, #0xf0]
	ldr	r7, [r8, #0x140]
	str	r7, [r6, #0xf4]
	ldr	r7, [r8, #0x150]
	str	r7, [r6, #0xf8]
	ldr	r7, [r8, #0x130]
	str	r7, [r6, #0xfc]
	ldr	r7, [r8, #0x120]
	str	r7, [r6, #0x100]
	ldr	r8, =L2				@ an L2 cache sync as found: what is left of the poll budget
	mov	r7, #0
	str	r7, [r8, #0x730]
	ldr	r9, =0x100000
5:	ldr	r7, [r8, #0x730]
	tst	r7, #1
	beq	6f
	subs	r9, r9, #1
	bne	5b
6:	str	r9, [r6, #0x104]
	ldr	r8, =CGC			@ power.dll's run state back at once (it waits for the next idle)
	ldr	r7, =0x201
	str	r7, [r8, #0xa4]
	mov	r7, #2
	str	r7, [r8, #0x158]
	ldr	r8, =L2				@ and the sync again
	mov	r7, #0
	str	r7, [r8, #0x730]
	ldr	r9, =0x100000
7:	ldr	r7, [r8, #0x730]
	tst	r7, #1
	beq	8f
	subs	r9, r9, #1
	bne	7b
8:	str	r9, [r6, #0x108]
	ldr	r7, [r6, #0x110]		@ the thread ID registers cpu_v6_do_resume does not restore:
	mcr	p15, 0, r7, c13, c0, 3		@ TPIDRURO holds current (CURRENT_POINTER_IN_TPIDRURO)
	ldr	r7, [r6, #0x114]
	mcr	p15, 0, r7, c13, c0, 2		@ TPIDRURW
	ldr	r7, [r6, #0x118]
	mcr	p15, 0, r7, c13, c0, 4		@ TPIDRPRW
	mrc	p15, 0, r7, c1, c0, 1
	str	r7, [r6, #0x58]			@ AUX as found
	mrc	p15, 0, r7, c1, c1, 2
	str	r7, [r6, #0x90]			@ NSACR as found (bits 10, 11: VFP for the non-secure world)
	mrc	p15, 0, r7, c1, c0, 2
	str	r7, [r6, #0x94]			@ CPACR as found
	ldr	r7, [r6, #0x78]			@ the way back: probe, own or cpu_resume
	ldr	r9, =0x9b0e
	cmp	r7, r9
	beq	.Lprobe
	ldr	r9, =0x0e0e
	cmp	r7, r9
	beq	.Lown
	ldr	r7, =0xc0de0001
	str	r7, [r6, #0x6c]			@ about to enter cpu_resume
	mov	r7, #0
	mcr	p15, 0, r7, c7, c10, 4
	b	cpu_resume

	/* probe: the marks only, then a warm reset (as reboot does: SoC reset 2 -> 0x20033114) */
.Lprobe:
	ldr	r7, =0xc0de0002
	str	r7, [r6, #0x6c]
	mov	r7, #0
	mcr	p15, 0, r7, c7, c10, 4
	ldr	r8, =0x20033114
	mov	r7, #2
	str	r7, [r8]
3:	b	3b

	/* own: cpu_resume's way minus the AUX write (cpu_v6_do_resume writes it; the non-secure world may
	 * not): the context cpu_suspend saved and cleaned to memory (+0x7c of the marks: its pa), then
	 * cpu_resume_mmu as cpu_v6_do_resume ends */
.Lown:
	ldr	r7, =0xc0de0003
	str	r7, [r6, #0x6c]
	cpsid	aif, #0x13
	ldr	r0, [r6, #0x7c]
	ldmia	r0!, {r1, r2, r3}		@ phys pgd (idmap), virtual sp, resume fn (not used)
	mov	sp, r2
	mov	ip, #0
	mcr	p15, 0, ip, c7, c14, 0		@ clean+invalidate D cache
	mcr	p15, 0, ip, c7, c5, 0		@ invalidate I cache
	mcr	p15, 0, ip, c7, c15, 0		@ clean+invalidate cache
	mcr	p15, 0, ip, c7, c10, 4
	mcr	p15, 0, ip, c13, c0, 1		@ reserved context ID
	ldmia	r0, {r4 - r9}			@ PID, DACR, TTBR1, AUX, CPACR, SCTLR
	mcr	p15, 0, r4, c13, c0, 0
	mcr	p15, 0, r5, c3, c0, 0
	orr	r1, r1, #(1 << 3)		@ TTB_FLAGS_UP (TTB_RGN_WBWA)
	mcr	p15, 0, r1, c2, c0, 0
	mcr	p15, 0, r6, c2, c0, 1
	mcr	p15, 0, ip, c2, c0, 2
	mcr	p15, 0, r8, c1, c0, 2
	mcr	p15, 0, ip, c7, c5, 4
	ldr	r10, =MARKS
	str	r7, [r10, #0x5c]		@ the AUX cpu_suspend saw
	ldr	r11, [r10, #0x60]
	orr	r11, r11, #0x80			@ CP15 back, the MMU still off
	str	r11, [r10, #0x60]
	/* the MMU on here, step by step with marks (cpu_resume_mmu's work): on the table of the task
	 * that slept (+0x80), which maps this page and the marks one to one, not on the idmap */
	ldr	r1, [r10, #0x80]
	mcr	p15, 0, r1, c2, c0, 0
	mcr	p15, 0, ip, c8, c7, 0
	mcr	p15, 0, ip, c7, c10, 4
	mcr	p15, 0, ip, c7, c5, 4
	ldr	r3, =rapuyama_sleep_after_mmu
	ldr	r12, [r10, #0x84]		@ the marks' ioremap VA, for after the switch to swapper
	mcr	p15, 0, r9, c1, c0, 0		@ the MMU on
	mrc	p15, 0, r0, c0, c0, 0
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 4
	nop
	nop
	ldr	r11, [r10, #0x60]
	orr	r11, r11, #0x40			@ the MMU on, still at the identity mapping
	str	r11, [r10, #0x60]
	mov	r10, r12
	bx	r3
ENDPROC(rapuyama_sleep_resume)
	.ltorg

/* own way, at the kernel's address now (r10: the marks' ioremap VA): cpu_resume_after_mmu's work */
ENTRY(rapuyama_sleep_after_mmu)
	ldr	r11, [r10, #0x60]
	orr	r11, r11, #0x100		@ at the kernel's address
	str	r11, [r10, #0x60]
	mrc	p15, 0, ip, c2, c0, 1		@ swapper_pg_dir (TTBR1) before the vmap'ed stack
	mcr	p15, 0, ip, c2, c0, 0
	mov	ip, #0
	mcr	p15, 0, ip, c8, c7, 0
	mcr	p15, 0, ip, c7, c5, 4
	ldr	r11, [r10, #0x60]
	orr	r11, r11, #0x200		@ on swapper_pg_dir
	str	r11, [r10, #0x60]
	ldr	r11, [sp]			@ the stack readable?
	str	r11, [r10, #0x88]
	str	sp, [r10, #0x8c]
	ldr	r11, [r10, #0x60]
	orr	r11, r11, #0x400		@ the stack read
	str	r11, [r10, #0x60]
	add	r11, sp, #0			@ the frame cpu_resume pops: r4-r11, pc
	add	r12, r10, #0xa0
	mov	r9, #9
4:	ldr	r8, [r11], #4
	str	r8, [r12], #4
	subs	r9, r9, #1
	bne	4b
	mov	r4, r10
	bl	cpu_init			@ the und/abt/irq banked registers
	ldr	r11, [r4, #0x60]
	orr	r11, r11, #0x800		@ after cpu_init
	str	r11, [r4, #0x60]
	mov	r0, #0
	ldmfd	sp!, {r4 - r11, pc}
ENDPROC(rapuyama_sleep_after_mmu)

/* VBAR during the guest call: the vector's number, lr, spsr and the fault registers, then stop */
	.balign 32
ENTRY(rapuyama_sleep_vectors)
	b	.Lv0
	b	.Lv1
	b	.Lv2
	b	.Lv3
	b	.Lv4
	b	.Lv5
	b	.Lv6
	b	.Lv7
.Lv0:	mov	r8, #0
	b	.Lvec
.Lv1:	mov	r8, #1
	b	.Lvec
.Lv2:	mov	r8, #2
	b	.Lvec
.Lv3:	mov	r8, #3
	b	.Lvec
.Lv4:	mov	r8, #4
	b	.Lvec
.Lv5:	mov	r8, #5
	b	.Lvec
.Lv6:	mov	r8, #6
	b	.Lvec
.Lv7:	mov	r8, #7
.Lvec:	ldr	r9, =MARKS
	str	r8, [r9, #0x50]
	str	lr, [r9, #0x38]
	mrs	r10, spsr
	str	r10, [r9, #0x3c]
	mrc	p15, 0, r10, c5, c0, 0
	str	r10, [r9, #0x40]
	mrc	p15, 0, r10, c6, c0, 0
	str	r10, [r9, #0x44]
	mrc	p15, 0, r10, c5, c0, 1
	str	r10, [r9, #0x48]
	mrc	p15, 0, r10, c6, c0, 2
	str	r10, [r9, #0x4c]
	ldr	r10, [r9, #0x60]
	orr	r10, r10, #0x10
	str	r10, [r9, #0x60]
	mov	r10, #0
	mcr	p15, 0, r10, c7, c10, 4
1:	b	1b
ENDPROC(rapuyama_sleep_vectors)
	.ltorg
