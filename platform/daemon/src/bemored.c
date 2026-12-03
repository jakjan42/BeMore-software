#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/signalfd.h>
#include <sys/stat.h>
#include <unistd.h>
#include <stdbool.h>

#include <../vendor/tomlc17.h>

/* ---- logging: stdout/stderr is captured by journald; "<N>" sets the priority ---- */
static void logmsg(int prio, const char *fmt, ...)
{
    va_list ap;
    printf("<%d>", prio);
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    putchar('\n');
}
#define LOG_ERR_   3
#define LOG_WARN_  4
#define LOG_INFO_  6

static void on_modified(const char *path)
{
    toml_result_t result = toml_parse_file_ex(path);

    if (!result.ok) {
        logmsg(LOG_ERR_, result.errmsg);
        return;
    }

exit:
    toml_free(result);
    logmsg(LOG_INFO_, "File modified: %s", path);
}

/* ------------------------------------------------------------------------- */
/* Daemon internals                                                          */
/* ------------------------------------------------------------------------- */

/* Fingerprint of the file. Includes inode (catches replace-by-rename edits)
 * and size (catches changes within the filesystem's mtime granularity). */
struct snap {
    int    exists;
    time_t mtime_sec;
    long   mtime_nsec;
    off_t  size;
    ino_t  ino;
};

static struct snap take_snapshot(const char *path)
{
    struct snap s = {0};
    struct stat st;
    if (!stat(path, &st)) {
        s.exists     = 1;
        s.mtime_sec  = st.st_mtim.tv_sec;
        s.mtime_nsec = st.st_mtim.tv_nsec;
        s.size       = st.st_size;
        s.ino        = st.st_ino;
    }
    return s;
}

static bool snap_equal(const struct snap *a, const struct snap *b)
{
    if (a->exists != b->exists)
        return false;
    if (!a->exists)
        return true;
    return a->mtime_sec == b->mtime_sec && a->mtime_nsec == b->mtime_nsec &&
           a->size == b->size && a->ino == b->ino;
}

int main(void)
{
    const char *path = getenv("WATCH_FILE");
    const char *iv   = getenv("CHECK_INTERVAL");
    double interval  = 5.0;

    setvbuf(stdout, NULL, _IOLBF, 0);

    if (!path || !*path) {
        logmsg(LOG_ERR_, "WATCH_FILE is not set");
        return 1;
    }

    if (iv && *iv) {
        char *end;
        double v = strtod(iv, &end);
        if (*end != '\0' || v <= 0) {
            logmsg(LOG_ERR_, "Invalid CHECK_INTERVAL: %s", iv);
            return 1;
        }
        interval = v;
    }
    int timeout_ms = (int)(interval * 1000.0);

    /* Receive signals through a file descriptor: no async-signal-safety issues,
     * and no race between "check flag" and "go to sleep". */
    sigset_t mask;
    sigemptyset(&mask);
    sigaddset(&mask, SIGTERM);
    sigaddset(&mask, SIGINT);
    sigaddset(&mask, SIGHUP);
    if (sigprocmask(SIG_BLOCK, &mask, NULL) < 0) {
        logmsg(LOG_ERR_, "sigprocmask: %s", strerror(errno));
        return 1;
    }
    int sfd = signalfd(-1, &mask, SFD_CLOEXEC);
    if (sfd < 0) {
        logmsg(LOG_ERR_, "signalfd: %s", strerror(errno));
        return 1;
    }

    struct snap last = take_snapshot(path);
    logmsg(LOG_INFO_, "Watching %s every %gs (currently %s)",
           path, interval, last.exists ? "present" : "missing");

    struct pollfd pfd = { .fd = sfd, .events = POLLIN };
    bool running = true;

    while (running) {
        int ret = poll(&pfd, 1, timeout_ms);   /* wakes on signal or after interval */
        if (ret < 0) {
            if (errno == EINTR)
                continue;
            logmsg(LOG_ERR_, "poll: %s", strerror(errno));
            return 1;
        }

        if (ret > 0) {                         /* a signal arrived */
            struct signalfd_siginfo si;
            if (read(sfd, &si, sizeof(si)) != (ssize_t)sizeof(si))
                continue;

            if (si.ssi_signo == SIGHUP) {
                logmsg(LOG_INFO_, "SIGHUP received: checking now");
            } else {
                logmsg(LOG_INFO_, "Received %s: shutting down",
                       si.ssi_signo == SIGTERM ? "SIGTERM" : "SIGINT");
                running = false;
                break;
            }
        }

        struct snap cur = take_snapshot(path);
        logmsg(LOG_INFO_, "Performing check...", path);
        if (!snap_equal(&cur, &last)) {
            if (!cur.exists)
                logmsg(LOG_WARN_, "Watched file disappeared: %s", path);
            else
                on_modified(path);

            last = cur;
        }
    }

    close(sfd);
    logmsg(LOG_INFO_, "Stopped");
    return 0;
}
