// LD_PRELOAD library for leapd (Ultraleap service 5.17.1): answers the Leap v1's
// GET_DESCRIPTOR requests from a cache, so they never reach the device again.
//
// The Leap v1 firmware can hang when it gets a GET_DESCRIPTOR request while it
// streams video; only a replug recovers it. leapd's built-in libusb polls the
// string descriptors about once per second. The first real answer to each
// request is cached; later requests are completed here through usbfs.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/ioctl.h>  // before usbdevice_fs.h
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#define MAX_FD 4096
#define MAX_FAKES 64
#define MAX_CAPTURES 16
#define MAX_CACHE 16
#define MAX_DESC 255
#define USB_MAJOR 189

enum { FD_UNKNOWN, FD_OTHER, FD_LEAP };

typedef struct {
  int fd;
  struct usbdevfs_urb *urb;
} Fake;

typedef struct {
  int fd;
  dev_t rdev;
  struct usbdevfs_urb *urb;
  uint16_t wvalue, windex;
} Capture;

typedef struct {
  dev_t rdev;
  uint16_t wvalue, windex, len;
  uint8_t data[MAX_DESC];
} Entry;

static int (*real_ioctl)(int, unsigned long, ...);
static int (*real_poll)(struct pollfd *, nfds_t, int);
static int (*real_close)(int);

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static unsigned char fd_class[MAX_FD];
static dev_t fd_rdev[MAX_FD];
static int pending[MAX_FD];  // fake completions not yet reaped, per fd
static int leap_fds;         // fds classified as the Leap
static int captures_used;
static Fake fakes[MAX_FAKES];
static Capture captures[MAX_CAPTURES];
static Entry cache[MAX_CACHE];
static int cache_used, cache_next;
static unsigned long served;
static int wake_fd = -1;

static void log_msg(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  fputs("leapd_fix: ", stderr);
  vfprintf(stderr, fmt, ap);
  fputc('\n', stderr);
  va_end(ap);
}

static void resolve(void) {
  if (!real_ioctl) real_ioctl = dlsym(RTLD_NEXT, "ioctl");
  if (!real_poll) real_poll = dlsym(RTLD_NEXT, "poll");
  if (!real_close) real_close = dlsym(RTLD_NEXT, "close");
}

__attribute__((constructor)) static void init(void) {
  resolve();
  wake_fd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  log_msg("loaded");
}

static int read_hex(const char *path, unsigned *out) {
  char buf[16] = {0};
  int fd = open(path, O_RDONLY | O_CLOEXEC);
  if (fd < 0) return -1;
  ssize_t n = read(fd, buf, sizeof buf - 1);
  real_close(fd);
  if (n <= 0) return -1;
  return sscanf(buf, "%x", out) == 1 ? 0 : -1;
}

// Classify a usbfs fd as the Leap or not. Checks the device number each time, so a
// reused fd number cannot keep a stale class. Called with the lock held.
static int is_leap(int fd, dev_t *rdev) {
  struct stat st;
  if (fd < 0 || fd >= MAX_FD || fstat(fd, &st) || !S_ISCHR(st.st_mode) || major(st.st_rdev) != USB_MAJOR)
    return 0;
  *rdev = st.st_rdev;
  if (fd_class[fd] != FD_UNKNOWN && fd_rdev[fd] == st.st_rdev) return fd_class[fd] == FD_LEAP;
  char path[96];
  unsigned vid = 0, pid = 0;
  snprintf(path, sizeof path, "/sys/dev/char/%u:%u/idVendor", major(st.st_rdev), minor(st.st_rdev));
  int ok = read_hex(path, &vid) == 0;
  snprintf(path, sizeof path, "/sys/dev/char/%u:%u/idProduct", major(st.st_rdev), minor(st.st_rdev));
  ok = ok && read_hex(path, &pid) == 0;
  int leap = ok && vid == 0xf182 && pid == 0x0003;
  if (fd_class[fd] == FD_LEAP) __atomic_sub_fetch(&leap_fds, 1, __ATOMIC_RELEASE);
  fd_class[fd] = leap ? FD_LEAP : FD_OTHER;
  fd_rdev[fd] = st.st_rdev;
  if (leap) __atomic_add_fetch(&leap_fds, 1, __ATOMIC_RELEASE);
  return leap;
}

static Entry *find(dev_t rdev, uint16_t wvalue, uint16_t windex) {
  for (int i = 0; i < cache_used; i++)
    if (cache[i].rdev == rdev && cache[i].wvalue == wvalue && cache[i].windex == windex) return &cache[i];
  return NULL;
}

// Complete a control GET_DESCRIPTOR from the cache. Returns 1 if it did.
static int submit_from_cache(int fd, struct usbdevfs_urb *urb) {
  if (urb->type != USBDEVFS_URB_TYPE_CONTROL || urb->endpoint != 0 || urb->buffer_length < 8) return 0;
  uint8_t *setup = urb->buffer;
  uint16_t wvalue = setup[2] | setup[3] << 8, windex = setup[4] | setup[5] << 8, wlength = setup[6] | setup[7] << 8;
  if (setup[0] != 0x80 || setup[1] != 6 || wlength == 0 || wlength > MAX_DESC || urb->buffer_length < 8 + wlength)
    return 0;

  int done = 0;
  dev_t rdev;
  pthread_mutex_lock(&lock);
  if (!is_leap(fd, &rdev)) goto out;
  Entry *e = find(rdev, wvalue, windex);
  // An answer is reusable if it holds the whole descriptor (bLength bytes), or enough bytes for this request.
  if (e && (e->len >= e->data[0] || wlength <= e->len)) {
    int slot = -1;
    for (int i = 0; i < MAX_FAKES && slot < 0; i++)
      if (!fakes[i].urb) slot = i;
    if (slot < 0) goto out;
    uint16_t n = e->len < wlength ? e->len : wlength;
    memcpy(setup + 8, e->data, n);
    urb->status = 0;
    urb->actual_length = n;
    urb->error_count = 0;
    fakes[slot] = (Fake){fd, urb};
    __atomic_add_fetch(&pending[fd], 1, __ATOMIC_RELEASE);
    done = 1;
    served++;
    if (served == 1 || served == 100 || served % 10000 == 0)
      log_msg("answered %lu descriptor requests from the cache", served);
  } else if (!e && captures_used < MAX_CAPTURES) {
    // Let it reach the device once, and keep the answer when it is reaped.
    captures[captures_used] = (Capture){fd, rdev, urb, wvalue, windex};
    __atomic_add_fetch(&captures_used, 1, __ATOMIC_RELEASE);
  }
out:
  pthread_mutex_unlock(&lock);
  if (done) {
    uint64_t one = 1;
    ssize_t w = write(wake_fd, &one, sizeof one);  // wakes poll() below
    (void)w;
  }
  return done;
}

static void drop_capture(struct usbdevfs_urb *urb, int keep) {
  for (int i = 0; i < captures_used; i++) {
    Capture c = captures[i];
    if (c.urb != urb) continue;
    captures[i] = captures[__atomic_sub_fetch(&captures_used, 1, __ATOMIC_RELEASE)];
    if (keep && urb->status == 0 && urb->actual_length > 0 && urb->actual_length <= MAX_DESC &&
        !find(c.rdev, c.wvalue, c.windex)) {
      Entry *e = &cache[cache_next];
      cache_next = (cache_next + 1) % MAX_CACHE;
      if (cache_used < MAX_CACHE) cache_used++;
      *e = (Entry){c.rdev, c.wvalue, c.windex, (uint16_t)urb->actual_length, {0}};
      memcpy(e->data, (uint8_t *)urb->buffer + 8, urb->actual_length);
      log_msg("cached descriptor %04x/%04x (%d bytes)", c.wvalue, c.windex, urb->actual_length);
    }
    return;
  }
}

static int pop_fake(int fd, struct usbdevfs_urb **out) {
  if (fd < 0 || fd >= MAX_FD || !__atomic_load_n(&pending[fd], __ATOMIC_ACQUIRE)) return 0;
  int done = 0;
  pthread_mutex_lock(&lock);
  for (int i = 0; i < MAX_FAKES && !done; i++)
    if (fakes[i].urb && fakes[i].fd == fd) {
      *out = fakes[i].urb;
      fakes[i].urb = NULL;
      __atomic_sub_fetch(&pending[fd], 1, __ATOMIC_RELEASE);
      done = 1;
    }
  pthread_mutex_unlock(&lock);
  return done;
}

static int is_fake(int fd, struct usbdevfs_urb *urb) {
  if (fd < 0 || fd >= MAX_FD || !__atomic_load_n(&pending[fd], __ATOMIC_ACQUIRE)) return 0;
  int found = 0;
  pthread_mutex_lock(&lock);
  for (int i = 0; i < MAX_FAKES && !found; i++) found = fakes[i].urb == urb && fakes[i].fd == fd;
  pthread_mutex_unlock(&lock);
  return found;
}

int ioctl(int fd, unsigned long req, ...) {
  va_list ap;
  va_start(ap, req);
  void *arg = va_arg(ap, void *);
  va_end(ap);
  resolve();

  switch (req) {
    case USBDEVFS_SUBMITURB:
      if (submit_from_cache(fd, arg)) return 0;
      break;
    case USBDEVFS_REAPURB:
    case USBDEVFS_REAPURBNDELAY:
      if (pop_fake(fd, arg)) return 0;
      break;
    case USBDEVFS_DISCARDURB:
      if (is_fake(fd, arg)) {  // already complete; the kernel says EINVAL for that
        errno = EINVAL;
        return -1;
      }
      break;
  }

  int r = real_ioctl(fd, req, arg);
  if (__atomic_load_n(&captures_used, __ATOMIC_ACQUIRE)) {
    if (req == USBDEVFS_SUBMITURB && r < 0) {
      int saved = errno;
      pthread_mutex_lock(&lock);
      drop_capture(arg, 0);
      pthread_mutex_unlock(&lock);
      errno = saved;
    } else if ((req == USBDEVFS_REAPURB || req == USBDEVFS_REAPURBNDELAY) && r == 0) {
      pthread_mutex_lock(&lock);
      drop_capture(*(struct usbdevfs_urb **)arg, 1);
      pthread_mutex_unlock(&lock);
    }
  }
  return r;
}

// libusb waits for completions with poll(), which the kernel wakes only for real URBs.
// Wake it for fake completions as well, and report the Leap fd as ready.
int poll(struct pollfd *fds, nfds_t nfds, int timeout) {
  resolve();
  if (!__atomic_load_n(&leap_fds, __ATOMIC_ACQUIRE) || nfds >= 256 || wake_fd < 0)
    return real_poll(fds, nfds, timeout);
  int has_leap = 0, ready = 0;
  for (nfds_t i = 0; i < nfds; i++) {
    int fd = fds[i].fd;
    if (fd >= 0 && fd < MAX_FD && fd_class[fd] == FD_LEAP && (fds[i].events & POLLOUT)) {
      has_leap = 1;
      if (__atomic_load_n(&pending[fd], __ATOMIC_ACQUIRE)) ready = 1;
    }
  }
  if (!has_leap) return real_poll(fds, nfds, timeout);

  struct pollfd local[nfds + 1];
  memcpy(local, fds, nfds * sizeof *fds);
  local[nfds] = (struct pollfd){wake_fd, POLLIN, 0};
  int r = real_poll(local, nfds + 1, ready ? 0 : timeout);
  if (r < 0) return r;
  if (local[nfds].revents & POLLIN) {
    uint64_t v;
    ssize_t w = read(wake_fd, &v, sizeof v);
    (void)w;
  }
  int n = 0;
  for (nfds_t i = 0; i < nfds; i++) {
    int fd = fds[i].fd;
    fds[i].revents = local[i].revents;
    if (fd >= 0 && fd < MAX_FD && fd_class[fd] == FD_LEAP && (fds[i].events & POLLOUT) &&
        __atomic_load_n(&pending[fd], __ATOMIC_ACQUIRE))
      fds[i].revents |= POLLOUT;
    if (fds[i].revents) n++;
  }
  return n;
}

int close(int fd) {
  resolve();
  if (fd >= 0 && fd < MAX_FD && fd_class[fd] != FD_UNKNOWN) {
    pthread_mutex_lock(&lock);
    if (fd_class[fd] == FD_LEAP) __atomic_sub_fetch(&leap_fds, 1, __ATOMIC_RELEASE);
    fd_class[fd] = FD_UNKNOWN;
    for (int i = 0; i < MAX_FAKES; i++)
      if (fakes[i].urb && fakes[i].fd == fd) fakes[i].urb = NULL;
    __atomic_store_n(&pending[fd], 0, __ATOMIC_RELEASE);
    for (int i = captures_used - 1; i >= 0; i--)
      if (captures[i].fd == fd) captures[i] = captures[__atomic_sub_fetch(&captures_used, 1, __ATOMIC_RELEASE)];
    pthread_mutex_unlock(&lock);
  }
  return real_close(fd);
}
