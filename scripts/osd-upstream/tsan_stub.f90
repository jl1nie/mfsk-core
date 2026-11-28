! No-op bodies for `first_call_tsan`'s bind(C) interface (WSJT-X v3.3.0-beta11's `lib/first_call_tsan.f90`):
! upstream's are ThreadSanitizer tokens (lib/ft8var/ft8_tsan.c); the oracle runs on one thread.
subroutine wsjt_tsan_acquire_first_call() bind(C, name='wsjt_tsan_acquire_first_call')
end subroutine wsjt_tsan_acquire_first_call

subroutine wsjt_tsan_release_first_call() bind(C, name='wsjt_tsan_release_first_call')
end subroutine wsjt_tsan_release_first_call
