/* linax kb2 tiny init/shell - Phase 1: boot to a shell on the console.
 * Freestanding static FLAT binary: raw syscalls only, no libc, so the
 * RAM footprint stays ~2 pages (text XIP from romfs flash). */
/* riscv generic syscall numbers */
#define __NR_read 63
#define __NR_write 64
#define __NR_clock_nanosleep 115
#define __NR_reboot 142
#define __NR_uname 160
#define __NR_sysinfo 179

static inline __attribute__((always_inline)) long sys3(long n, long a, long b, long c)
{
	register long a0 asm("a0") = a;
	register long a1 asm("a1") = b;
	register long a2 asm("a2") = c;
	register long a7 asm("a7") = n;
	asm volatile("ecall" : "+r"(a0) : "r"(a1), "r"(a2), "r"(a7) : "memory");
	return a0;
}

static inline __attribute__((always_inline)) int slen(const char *s)
{
	int n = 0;
	while (s[n])
		n++;
	return n;
}

static inline __attribute__((always_inline)) void puts1(const char *s)
{
	sys3(__NR_write, 1, (long)s, slen(s));
}

static inline __attribute__((always_inline)) void putnum(unsigned long v)
{
	char buf[12];
	int i = 11;
	buf[i] = 0;
	if (!v)
		buf[--i] = '0';
	while (v) {
		buf[--i] = '0' + (v % 10);
		v /= 10;
	}
	puts1(buf + i);
}

static inline __attribute__((always_inline)) int scmp(const char *a, const char *b)
{
	while (*a && *a == *b) {
		a++;
		b++;
	}
	return *a - *b;
}

struct utsname {
	char sysname[65], nodename[65], release[65], version[65], machine[65], domainname[65];
};
struct sysinfo {
	long uptime;
	unsigned long loads[3];
	unsigned long totalram, freeram, sharedram, bufferram;
	unsigned long totalswap, freeswap;
	unsigned short procs, pad;
	unsigned long totalhigh, freehigh;
	unsigned int mem_unit;
	char _f[0];
};

/* asm-generic struct termios (uapi): 4 tcflag, c_line, c_cc[19], 2 speed */
struct termios {
	unsigned int c_iflag, c_oflag, c_cflag, c_lflag;
	unsigned char c_line;
	unsigned char c_cc[19];
	unsigned int c_ispeed, c_ospeed;
};
#define __NR_ioctl 29
#define TCGETS 0x5401
#define TCSETS 0x5402
#define INLCR  0x0040
#define ICRNL  0x0100
#define ICANON 0x0002
#define ECHO   0x0008

int last_term;

static inline __attribute__((always_inline)) int readline(char *buf, int max)
{
	int n = 0;
	/* Terminals send Enter as CR, LF, CR+LF or LF+CR.  The
	 * line ends at the first of the pair; the second one is
	 * swallowed here so it cannot submit an empty line. */
	int swallow = (last_term == '\r') ? '\n' :
		      (last_term == '\n') ? '\r' : 0;

	while (n < max - 1) {
		char c;
		long r = sys3(__NR_read, 0, (long)&c, 1);
		if (r <= 0) {
			/* No timers run on this kernel (the CLIC level is
			 * never popped), so a blocking sleep would never
			 * return.  Yield and retry instead. */
			sys3(124, 0, 0, 0); /* sched_yield */
			continue;
		}
		if (swallow && c == swallow) {
			swallow = 0;
			continue;
		}
		swallow = 0;
		if (c == '\r' || c == '\n') {
			last_term = c;
			puts1("\n");
			break;
		}
		if (c == 0x7f || c == 0x08) {
			if (n > 0) {
				n--;
				sys3(__NR_write, 1, (long)"\b \b", 3);
			}
			continue;
		}
		buf[n++] = c;
		sys3(__NR_write, 1, (long)&c, 1);
	}
	buf[n] = 0;
	return n;
}

char line[128];

/* LINAX kb2: command handlers are noinline on purpose.
 * This kernel's trap return sacrifices t0 (it holds the
 * return PC after any syscall), so a string pointer the
 * compiler caches in t0 across the readline syscalls is
 * destroyed -- the help print showed that as 5 code bytes.
 * Inside a noinline handler every literal address is
 * materialized after the last syscall and consumed by the
 * write syscall itself, so the clobber cannot bite. */
__attribute__((noinline)) static void do_help(void)
{
	puts1("help echo uname mem reboot\n");
}

__attribute__((noinline)) static void do_echo(const char *arg)
{
	puts1(arg);
	puts1("\n");
}

__attribute__((noinline)) static void do_uname(void)
{
	struct utsname u;

	if (sys3(__NR_uname, (long)&u, 0, 0) == 0) {
		puts1(u.sysname); puts1(" ");
		puts1(u.release); puts1(" ");
		puts1(u.machine); puts1("\n");
	}
}

__attribute__((noinline)) static void do_mem(void)
{
	struct sysinfo si;

	if (sys3(__NR_sysinfo, (long)&si, 0, 0) == 0) {
		puts1("total "); putnum(si.totalram >> 10);
		puts1("K free "); putnum(si.freeram >> 10);
		puts1("K\n");
	}
}

__attribute__((noinline)) static void do_unknown(void)
{
	puts1("unknown command\n");
}

/* The banner is the LinaX logo, byte-identical to the one
 * LinaX(cyd) prints (extracted from the shipped cyd image),
 * with the (kb2) name and live sysinfo values in the same
 * format as the cyd mini init. */
__attribute__((noinline)) static void show_banner(void)
{
	struct sysinfo si;

	puts1("\n _      _                   _\n| |    (_)             _   / / (TM)\n| |     _  _ __   _ _  \\ \\/ /\n| |    | ||  _ \\ / _  | \\  /\n| |___ | || | | | (_| | /  \\\n|_____||_||_| |_|\\__,_|/ /\\_\\\n                      / /\nPure 32bit C-Kernel  /_/\n");
	puts1("LinaX(kb2) mini init\n");
	if (sys3(__NR_sysinfo, (long)&si, 0, 0) == 0) {
		puts1("totalram: "); putnum(si.totalram >> 10);
		puts1(" kB\n");
		puts1("freeram:  "); putnum(si.freeram >> 10);
		puts1(" kB\n");
		puts1("procs:    "); putnum(si.procs);
		puts1("\n");
	}
	puts1("type 'help'\n");
}

void _start(void)
{
	struct termios t;

	/* The console tty defaults to canonical+echo; this shell
	 * does its own line editing, so switch both off. */
	if (sys3(__NR_ioctl, 0, TCGETS, (long)&t) == 0) {
		t.c_lflag &= ~(ICANON | ECHO);
		/* Without this the tty maps CR -> NL (ICRNL), so a
		 * CR+LF Enter arrives as two newlines and every
		 * command is followed by an empty line (seen on
		 * real hardware as a doubled prompt). */
		t.c_iflag &= ~(ICRNL | INLCR);
		sys3(__NR_ioctl, 0, TCSETS, (long)&t);
	}
	show_banner();
	for (;;) {
		char *p, *arg;
		struct utsname u;
		struct sysinfo si;
		long ts[2] = { 1, 0 };

		puts1("kb2> ");
		readline(line, sizeof(line));
		p = line;
		while (*p == ' ')
			p++;
		arg = p;
		while (*arg && *arg != ' ')
			arg++;
		if (*arg) {
			*arg++ = 0;
			while (*arg == ' ')
				arg++;
		}
		if (!scmp(p, "help")) {
			do_help();
		} else if (!scmp(p, "echo")) {
			do_echo(arg);
		} else if (!scmp(p, "uname")) {
			do_uname();
		} else if (!scmp(p, "mem")) {
			do_mem();
		} else if (!scmp(p, "reboot")) {
			sys3(__NR_reboot, 0xfee1dead, 672274793, 0x1234567);
		} else if (*p) {
			do_unknown();
		}
	}
}
