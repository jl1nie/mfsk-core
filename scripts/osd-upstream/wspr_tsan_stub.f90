! No-op bodies for the ThreadSanitizer tokens `osdwspr.f90` (v3.3.0-beta11) declares (lib/wsprd/wspr_tsan.c); the oracle runs on one thread.
subroutine wspr_tsan_acquire_generator() bind(C, name='wspr_tsan_acquire_generator')
end subroutine wspr_tsan_acquire_generator

subroutine wspr_tsan_release_generator() bind(C, name='wspr_tsan_release_generator')
end subroutine wspr_tsan_release_generator
