// The firmware has a global named bind, so the libc call lives here.
#include <sys/socket.h>

int linux_sock_bind(int fd, __CONST_SOCKADDR_ARG addr, socklen_t len)
{
    return bind(fd, addr, len);
}
