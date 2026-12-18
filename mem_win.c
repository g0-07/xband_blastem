/*
 Copyright 2013 Michael Pavone
 This file is part of BlastEm.
 BlastEm is free software distributed under the terms of the GNU General Public License version 3 or greater. See COPYING for full license text.
*/

#include "mem.h"
#include <windows.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

void xband_dump_state(uint32_t fault_addr);

/*
 * BlastEm's JIT chains code chunks with 32-bit-relative `jmp` instructions
 * (gen_x86.c::jmp_nocheck). Two chunks more than 2 GB apart in virtual
 * memory therefore can't be reached, and the JIT bails out with
 *   "jmp: ... out of range of a 32-bit displacement".
 *
 * The original `VirtualAlloc(NULL, ...)` lets Windows pick anywhere in the
 * 128 TB user address space; on long-running sessions a new commit can
 * easily land that far from the previous code. We instead reserve a large
 * contiguous range up-front and hand out commits inside it. Reservation
 * costs no committed memory; only commits use real RAM.
 *
 * Size: just under the 2 GB jmp range so we (a) never run out and (b)
 * stay reachable from anywhere within the arena. If reservation fails we
 * shrink and retry — Windows can refuse a single 1.9 GB reservation if
 * the address space is fragmented.
 */
/* 512 MB is comfortably below any 32-bit jmp limit (the actual cap is
 * 2 GB so we have ~3.7× headroom relative to the largest valid disp).
 * 1.9 GB was tried first but seemed to interact badly with Windows on
 * machines running two BlastEm instances concurrently — caused early
 * STATUS_STACK_BUFFER_OVERRUN crashes. */
#define JIT_RESERVE_MAX   ( 512ULL * 1024ULL * 1024ULL)  /* 512 MB */
#define JIT_RESERVE_MIN   ( 128ULL * 1024ULL * 1024ULL)  /* fall-back floor */

static uint8_t *jit_arena_base = NULL;
static uint8_t *jit_arena_cur  = NULL;
static uint8_t *jit_arena_end  = NULL;

// Telemetry: current arena fill for the periodic [xband-jit] heartbeat —
// the arena is a monotonic allocator, so runaway retranslation is fatal.
size_t xband_jit_arena_used(void)
{
	return jit_arena_base ? (size_t)(jit_arena_cur - jit_arena_base) : 0;
}

void * alloc_code(size_t *size)
{
	*size += PAGE_SIZE - (*size & (PAGE_SIZE - 1));

	if (!jit_arena_base) {
		// Place the arena close to BlastEm's text segment so JIT-emitted
		// 32-bit-relative `call`/`jmp` to BlastEm helpers stay reachable.
		// Hint is computed RELATIVE TO code_addr (not 4GB-aligned base),
		// so the arena lands within ±2GB of code regardless of where in
		// the 4GB block code happens to be.
		size_t reserve = JIT_RESERVE_MAX;
		uintptr_t code_addr = (uintptr_t)&alloc_code;
		while (reserve >= JIT_RESERVE_MIN) {
			// Try positions both above and below code_addr.
			// Constraint: arena_base in [code_addr - 2GB + reserve,
			// code_addr + 2GB - reserve] so all of arena is within ±2GB.
			// 64 MB padding from code_addr to avoid clashing with any
			// surrounding image data.
			static const intptr_t offsets[] = {
				 0x04000000,  0x10000000,  0x20000000,  0x40000000,
				-(intptr_t)0x40000000 - 0x04000000,  // arena below code, end ~64MB before
				-(intptr_t)0x60000000 - 0x04000000,
				 0x60000000,
				 0   /* sentinel = NULL hint */
			};
			for (size_t i = 0; i < sizeof(offsets)/sizeof(offsets[0]); i++) {
				void *hint = offsets[i]
				    ? (void *)(code_addr + offsets[i])
				    : NULL;
				jit_arena_base = VirtualAlloc(hint, reserve,
				                              MEM_RESERVE, PAGE_NOACCESS);
				if (jit_arena_base) {
					jit_arena_cur = jit_arena_base;
					jit_arena_end = jit_arena_base + reserve;
					intptr_t dist_lo = (intptr_t)jit_arena_base - (intptr_t)code_addr;
					intptr_t dist_hi = (intptr_t)jit_arena_end   - (intptr_t)code_addr;
					fprintf(stderr,
						"[jit-arena] reserved %zu MB at %p..%p (code at %p, dist=%lld..%lld MB)\n",
						reserve / (1024*1024),
						(void*)jit_arena_base, (void*)jit_arena_end,
						(void*)code_addr,
						(long long)dist_lo / (1024*1024),
						(long long)dist_hi / (1024*1024));
					// Reject placements outside ±2 GB — they'd cause
					// jmp-out-of-range errors during JIT execution.
					if (dist_lo < -0x7E000000LL || dist_hi > 0x7E000000LL) {
						fprintf(stderr,
							"[jit-arena] REJECTED — outside ±2 GB jmp range, retrying\n");
						VirtualFree(jit_arena_base, 0, MEM_RELEASE);
						jit_arena_base = NULL;
						jit_arena_cur = NULL;
						jit_arena_end = NULL;
						continue;
					}
					break;
				}
			}
			if (jit_arena_base) break;
			reserve /= 2;
		}
		if (!jit_arena_base) {
			fprintf(stderr, "[jit-arena] reservation FAILED — using bare VirtualAlloc\n");
		}
	}

	if (jit_arena_cur && jit_arena_cur + *size <= jit_arena_end) {
		void *p = VirtualAlloc(jit_arena_cur, *size,
		                       MEM_COMMIT, PAGE_EXECUTE_READWRITE);
		if (p) {
			jit_arena_cur += *size;
			return p;
		}
		fprintf(stderr,
			"[jit-arena] commit failed (size=%zu cur=%p end=%p err=%lu) — falling back\n",
			*size, (void*)jit_arena_cur, (void*)jit_arena_end,
			GetLastError());
	}

	if (jit_arena_cur && jit_arena_cur + *size > jit_arena_end) {
		static int dumped;
		if (!dumped) {
			dumped = 1;
			fprintf(stderr,
				"[jit-arena] EXHAUSTED (used=%zu MB) — fallback may break 32-bit jmp\n",
				(size_t)(jit_arena_cur - jit_arena_base) / (1024*1024));
			extern void m68k_dump_inval_callers(void);
			m68k_dump_inval_callers();
			extern void dump_alloc_sites(void);
			dump_alloc_sites();
			extern void dump_jit_stats(void);
			dump_jit_stats();
		}
	}

	// Fallback if reservation/commit failed or arena exhausted.
	return VirtualAlloc(NULL, *size, MEM_COMMIT | MEM_RESERVE,
	                    PAGE_EXECUTE_READWRITE);
}

/*
 * Vectored Exception Handler — installed at process startup. Catches
 * ACCESS_VIOLATIONs that would otherwise terminate the process without
 * a useful diagnostic. We dump:
 *   - the exception code and faulting address
 *   - all 16 x86_64 GPRs
 *   - whether RIP is inside the JIT arena (vs. BlastEm code, vs. heap)
 *   - up to 64 bytes of code around RIP
 *   - the top of the stack at RSP
 *   - the FRED state (via xband_dump_state)
 * Then we return EXCEPTION_CONTINUE_SEARCH so the OS still terminates
 * the process and any configured WER/dump collection runs as usual.
 *
 * This is our substitute for WinDbg attach — same information, runs
 * unattended, doesn't need any external tooling.
 */
static int safe_read(const void *p, void *dst, size_t n)
{
	MEMORY_BASIC_INFORMATION mbi;
	if (!VirtualQuery(p, &mbi, sizeof mbi)) return 0;
	if (mbi.State != MEM_COMMIT) return 0;
	DWORD bad = PAGE_NOACCESS | PAGE_GUARD;
	if (mbi.Protect & bad) return 0;
	// Don't cross a page boundary unless the next page is also committed.
	uintptr_t page_end = ((uintptr_t)p & ~((uintptr_t)0xFFF)) + 0x1000;
	if ((uintptr_t)p + n > page_end) {
		size_t in_page = page_end - (uintptr_t)p;
		if (!safe_read(p, dst, in_page)) return 0;
		return safe_read((const uint8_t*)p + in_page,
		                 (uint8_t*)dst + in_page, n - in_page);
	}
	memcpy(dst, p, n);
	return 1;
}

static const char *classify_rip(uintptr_t rip)
{
	if (jit_arena_base && rip >= (uintptr_t)jit_arena_base &&
	    rip <  (uintptr_t)jit_arena_end) return "JIT arena";
	MEMORY_BASIC_INFORMATION mbi;
	if (VirtualQuery((void*)rip, &mbi, sizeof mbi)) {
		if (mbi.Type == MEM_IMAGE)   return "module (likely blastem.exe or DLL)";
		if (mbi.Type == MEM_MAPPED)  return "mapped file";
		if (mbi.Type == MEM_PRIVATE) return "private (heap/stack/JIT-fallback)";
	}
	return "unknown";
}

static LONG WINAPI xband_crash_handler(EXCEPTION_POINTERS *info)
{
	EXCEPTION_RECORD *er = info->ExceptionRecord;
	CONTEXT *ctx = info->ContextRecord;
	// Only intervene for fatal exceptions — let small "first-chance"
	// stuff (page-guard tripping, etc.) flow through to whoever set
	// them. AV / illegal-instr / stack-overflow are the ones we want.
	switch (er->ExceptionCode) {
	case EXCEPTION_ACCESS_VIOLATION:
	case EXCEPTION_ILLEGAL_INSTRUCTION:
	case EXCEPTION_STACK_OVERFLOW:
	case EXCEPTION_PRIV_INSTRUCTION:
	case EXCEPTION_IN_PAGE_ERROR:
		break;
	default:
		return EXCEPTION_CONTINUE_SEARCH;
	}

	// Re-entrancy guard: if the handler itself crashes, don't recurse.
	static volatile LONG in_handler = 0;
	if (InterlockedExchange(&in_handler, 1)) return EXCEPTION_CONTINUE_SEARCH;

	fprintf(stderr, "\n========== HOST EXCEPTION ==========\n");
	const char *kind = "unknown";
	switch (er->ExceptionCode) {
	case EXCEPTION_ACCESS_VIOLATION:    kind = "ACCESS_VIOLATION";    break;
	case EXCEPTION_ILLEGAL_INSTRUCTION: kind = "ILLEGAL_INSTRUCTION"; break;
	case EXCEPTION_STACK_OVERFLOW:      kind = "STACK_OVERFLOW";      break;
	case EXCEPTION_PRIV_INSTRUCTION:    kind = "PRIV_INSTRUCTION";    break;
	case EXCEPTION_IN_PAGE_ERROR:       kind = "IN_PAGE_ERROR";       break;
	}
	fprintf(stderr, "  code = 0x%08lX (%s)\n", er->ExceptionCode, kind);

	if (er->ExceptionCode == EXCEPTION_ACCESS_VIOLATION ||
	    er->ExceptionCode == EXCEPTION_IN_PAGE_ERROR) {
		ULONG_PTR op   = er->ExceptionInformation[0]; // 0=read 1=write 8=DEP
		ULONG_PTR addr = er->ExceptionInformation[1];
		const char *opstr = (op == 0) ? "read" : (op == 1) ? "write" : (op == 8) ? "execute(DEP)" : "?";
		fprintf(stderr, "  fault: %s at 0x%016llX\n", opstr, (unsigned long long)addr);
	}

#if defined(_M_X64) || defined(__x86_64__)
	fprintf(stderr,
		"  RIP=%016llX  RSP=%016llX  RBP=%016llX\n"
		"  RAX=%016llX  RBX=%016llX  RCX=%016llX  RDX=%016llX\n"
		"  RSI=%016llX  RDI=%016llX  R8 =%016llX  R9 =%016llX\n"
		"  R10=%016llX  R11=%016llX  R12=%016llX  R13=%016llX\n"
		"  R14=%016llX  R15=%016llX  EFL=%08lX\n",
		(unsigned long long)ctx->Rip, (unsigned long long)ctx->Rsp, (unsigned long long)ctx->Rbp,
		(unsigned long long)ctx->Rax, (unsigned long long)ctx->Rbx, (unsigned long long)ctx->Rcx, (unsigned long long)ctx->Rdx,
		(unsigned long long)ctx->Rsi, (unsigned long long)ctx->Rdi, (unsigned long long)ctx->R8,  (unsigned long long)ctx->R9,
		(unsigned long long)ctx->R10, (unsigned long long)ctx->R11, (unsigned long long)ctx->R12, (unsigned long long)ctx->R13,
		(unsigned long long)ctx->R14, (unsigned long long)ctx->R15, ctx->EFlags);

	fprintf(stderr, "  RIP region: %s\n", classify_rip((uintptr_t)ctx->Rip));
	if (jit_arena_base) {
		fprintf(stderr, "  JIT arena: %p..%p (used %zu MB)\n",
			(void*)jit_arena_base, (void*)jit_arena_end,
			(size_t)(jit_arena_cur - jit_arena_base) / (1024*1024));
	}

	// Module-relative RIP + short backtrace: module+offset is directly
	// resolvable against objdump of the build, unlike raw ASLR'd addresses.
	{
		HMODULE exe = GetModuleHandleA(NULL);
		fprintf(stderr, "  exe base = %p  RIP-exe = 0x%llX\n", (void*)exe,
			(unsigned long long)(ctx->Rip - (ULONG_PTR)exe));
		void *frames[14];
		USHORT n = CaptureStackBackTrace(0, 14, frames, NULL);
		for (USHORT i = 0; i < n; i++) {
			HMODULE m = NULL;
			GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
				GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, (LPCSTR)frames[i], &m);
			if (m) {
				char name[MAX_PATH];
				name[0] = 0;
				GetModuleFileNameA(m, name, sizeof name);
				const char *bn = name;
				for (const char *p = name; *p; p++) if (*p == '\\' || *p == '/') bn = p + 1;
				fprintf(stderr, "   #%-2u %s+0x%llX\n", i, bn,
					(unsigned long long)((ULONG_PTR)frames[i] - (ULONG_PTR)m));
			} else {
				fprintf(stderr, "   #%-2u %p (jit/unknown)\n", i, frames[i]);
			}
		}
	}

	// Code bytes around RIP.
	uint8_t code[64];
	const uint8_t *base = (const uint8_t *)(ctx->Rip - 16);
	if (safe_read(base, code, sizeof code)) {
		fprintf(stderr, "  code @ RIP-16..RIP+47:\n   ");
		for (int i = 0; i < 64; i++) {
			if (i == 16) fprintf(stderr, " >>");
			fprintf(stderr, " %02X", code[i]);
			if (i == 16) fprintf(stderr, "<<");
		}
		fprintf(stderr, "\n");
	} else {
		fprintf(stderr, "  code @ RIP unreadable\n");
	}

	// Top of stack — 16 qwords at RSP.
	uint64_t stk[16];
	if (safe_read((void*)ctx->Rsp, stk, sizeof stk)) {
		fprintf(stderr, "  stack @ RSP:\n");
		for (int i = 0; i < 16; i++) {
			fprintf(stderr, "    [RSP+%02X] = %016llX\n", i*8, (unsigned long long)stk[i]);
		}
	}

	// RSI is BlastEm's m68k_context pointer in the x86_64 JIT calling
	// convention. If it points at valid memory, dump its first 512 bytes
	// (covers dregs/aregs/last_prefetch + a chunk of options pointer).
	uint8_t m68kctx[512];
	if (ctx->Rsi && safe_read((void*)ctx->Rsi, m68kctx, sizeof m68kctx)) {
		fprintf(stderr, "  m68k_context (RSI=%016llX) first 64 bytes:\n   ",
			(unsigned long long)ctx->Rsi);
		for (int i = 0; i < 64; i++) {
			fprintf(stderr, " %02X", m68kctx[i]);
			if ((i & 15) == 15 && i < 63) fprintf(stderr, "\n   ");
		}
		fprintf(stderr, "\n");
	}
#else
	fprintf(stderr, "  (non-x86_64 build — register dump skipped)\n");
#endif

	// FRED state — the same dump we'd get from m68k_out_of_bounds_execution.
	// Pass the fault address so the log line ties everything together.
	uintptr_t faddr = (er->ExceptionCode == EXCEPTION_ACCESS_VIOLATION ||
	                   er->ExceptionCode == EXCEPTION_IN_PAGE_ERROR)
	                  ? (uintptr_t)er->ExceptionInformation[1] : 0;
	xband_dump_state((uint32_t)(faddr & 0xFFFFFFFFu));

	fprintf(stderr, "==========================================\n\n");
	fflush(stderr);
	// Don't reset in_handler — once we crashed we crashed. Process is dead.
	return EXCEPTION_CONTINUE_SEARCH;
}

void install_crash_handler(void)
{
	AddVectoredExceptionHandler(1 /* first */, xband_crash_handler);
}
