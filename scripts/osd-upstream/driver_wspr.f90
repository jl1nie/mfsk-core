#ifdef WSPR_BOXES
#define OSDCALL call osdwspr(ss(:,i),ap,nd(i),cw,nhardmin,dmin,boxes)
#else
#define OSDCALL call osdwspr(ss(:,i),ap,nd(i),cw,nhardmin,dmin)
#endif
program osd_driver
! Feeds WSJT-X's osdwspr (unmodified) the records in argv(1), writes its outputs to argv(2), and times the calls
! (repeated argv(3) times). Built with -cpp; -DWSPR_BOXES for v3.3.0-beta11, whose osdwspr takes the pattern boxes (rc1's does not).
  implicit none
  integer, parameter :: N=162
  integer :: nrec, i, irep, nrep, nhardmin
  integer*1, allocatable :: cwo(:,:)
  real, allocatable :: ss(:,:), dmo(:)
  integer, allocatable :: nd(:), nho(:)
  integer*1 cw(N), ap(N)
  integer, allocatable :: boxes(:)
  real dmin
  character(len=256) :: fin, fout, arg
  integer(8) :: t0, t1, rate
  call get_command_argument(1, fin); call get_command_argument(2, fout)
  call get_command_argument(3, arg); read(arg,*) nrep
  open(10, file=fin, access='stream', form='unformatted', status='old')
  read(10) nrec
  allocate(ss(N,nrec), nd(nrec), cwo(N,nrec), dmo(nrec), nho(nrec), boxes(537001))
  boxes = 0
  ap = 0
  do i=1,nrec
     read(10) nd(i), ss(:,i)
  enddo
  close(10)
  call system_clock(t0, rate)
  do irep=1,nrep
     do i=1,nrec
        OSDCALL
        if(irep.eq.1) then
           cwo(:,i)=cw; nho(i)=nhardmin; dmo(i)=dmin
        endif
     enddo
  enddo
  call system_clock(t1)
  write(*,'(a,i0,a,f10.2,a)') 'records=', nrec, '  us/call=', &
       1.0d6*dble(t1-t0)/dble(rate)/dble(nrec*nrep), ''
  open(11, file=fout, access='stream', form='unformatted', status='replace')
  do i=1,nrec
     write(11) nho(i), dmo(i), cwo(:,i)
  enddo
  close(11)
end program osd_driver
