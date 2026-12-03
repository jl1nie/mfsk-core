@ The host's side, as the app's C shell gives it: an allocator and a halt. Stubs, so that the linker keeps what calls them
@ (a null-returning allocator in Rust lets LLVM prune everything after the first allocation, and the numbers come out small).
.global host_alloc
.global host_free
.global host_halt
host_alloc: bx lr
host_free: bx lr
host_halt: b host_halt
