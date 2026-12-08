// The firmware has a global named bind. A call to bind() in this
// binary is linked to that object, so use the syscall directly.
#include <sys/socket.h>
#include <sys/syscall.h>
#include <unistd.h>

int linux_sock_bind(int fd, const struct sockaddr *addr, socklen_t len)
{
    return (int)syscall(SYS_bind, fd, addr, len);
}
