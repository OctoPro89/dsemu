#pragma once
// DSEMU_DIAG=1 (compile with -DDSEMU_DIAG=1, or change the default below) turns on all the always-running diagnostic
// instrumentation that feeds dsemu_diag.txt: the hardware-register access ring, 2D register write profiling, the PC
// sampler, interrupt/VRAMCNT/3D-command counters, per-polygon 3D statistics and per-frame host timing. They cost real
// host time, so they are off by default. The report itself (F1 in the Win32 frontend) still works with it off; the
// sections that depend on this data are just empty.
#ifndef DSEMU_DIAG
#define DSEMU_DIAG 0
#endif
