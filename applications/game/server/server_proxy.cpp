/*
** showip.c -- show IP addresses for a host given on the command line
*/
#include "server_proxy.h"
#include "logger/logger.h"
// #include <stdio.h>
#include <arpa/inet.h>
#include <errno.h>
#include <netdb.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

#define MYPORT "3490"   // the port users will be connecting to
#define BACKLOG 10      // how many pending connections queue will hold
#define MAXDATASIZE 100 // max number of bytes we can get at once

void sigchld_handler(int s) {
    // waitpid() might overwrite errno, so we save and restore it:
    int saved_errno = errno;

    while (waitpid(-1, NULL, WNOHANG) > 0)
        ;

    errno = saved_errno;
}

// get sockaddr, IPv4 or IPv6:
void *get_in_addr(struct sockaddr *sa) {
    if (sa->sa_family == AF_INET) {
        return &(((struct sockaddr_in *)sa)->sin_addr);
    }

    return &(((struct sockaddr_in6 *)sa)->sin6_addr);
}

ServerProxy::ServerProxy() {
    struct addrinfo hints, *res, *p;
    int status;
    char ipstr[INET6_ADDRSTRLEN];
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_UNSPEC; // AF_INET or AF_INET6 to force version
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_PASSIVE; // fill in my IP for me

    if ((status = getaddrinfo(NULL, MYPORT, &hints, &res)) != 0) {
        VLogging.getLogger("Server Proxy").VError("getaddr info error {}", gai_strerror(status));
        return;
    }

    int yes = 1;
    // int sockfd, new_fd;  // listen on sock_fd, new connection on new_fd
    for (p = res; p != NULL; p = p->ai_next) {
        void *addr;
        // char *ipver;
        std::string_view ipver;

        // get the pointer to the address itself,
        // different fields in IPv4 and IPv6:
        if (p->ai_family == AF_INET) { // IPv4
            // struct sockaddr_in *ipv4 = (struct sockaddr_in *)p->ai_addr;
            struct sockaddr_in *ipv4 = reinterpret_cast<struct sockaddr_in *>(p->ai_addr);
            addr = &(ipv4->sin_addr);
            ipver = "IPv4";
        } else { // IPv6
            struct sockaddr_in6 *ipv6 = reinterpret_cast<struct sockaddr_in6 *>(p->ai_addr);
            addr = &(ipv6->sin6_addr);
            ipver = "IPv6";
        }

        // convert the IP to a string and print it:
        inet_ntop(p->ai_family, addr, ipstr, sizeof(ipstr));
        // printf("  %s: %s\n", ipver, ipstr);
        VLogging.getLogger("Server Proxy").VInfo(" {}: {}", ipver, ipstr);
        if ((sockfd = socket(p->ai_family, p->ai_socktype, p->ai_protocol)) == -1) {
            // perror("server: socket");
            VLogging.getLogger("Server Proxy").VError("server: socket");
            continue;
        }

        if (setsockopt(sockfd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(int)) == -1) {
            // perror("setsockopt");
            VLogging.getLogger("Server Proxy").VError("setsockopt");
            exit(1);
        }

        if (bind(sockfd, p->ai_addr, p->ai_addrlen) == -1) {
            close(sockfd);
            // perror("server: bind");
            VLogging.getLogger("Server Proxy").VError("server: bind");
            continue;
        }

        break;
    }

    freeaddrinfo(res); // free the linked list
    struct sigaction sa;
    if (p == NULL) {
        // fprintf(stderr, "server: failed to bind\n");
        VLogging.getLogger("Server Proxy").VError("server: failed to bind");
        exit(1);
    }

    if (listen(sockfd, BACKLOG) == -1) {
        // perror("listen");
        VLogging.getLogger("Server Proxy").VError("listen failed");
        exit(1);
    }

    sa.sa_handler = sigchld_handler; // reap all dead processes
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = SA_RESTART;
    if (sigaction(SIGCHLD, &sa, NULL) == -1) {
        // perror("sigaction");
        VLogging.getLogger("Server Proxy").VError("sigaction failed");
        exit(1);
    }
    struct sockaddr_storage their_addr; // connector's address information
    socklen_t sin_size;
    char s[INET6_ADDRSTRLEN];
    sin_size = sizeof(their_addr);
    new_fd = accept(sockfd, reinterpret_cast<struct sockaddr *>(&their_addr), &sin_size);
    if (new_fd == -1) {
        // perror("accept");
        // continue;
        VLogging.getLogger("Server Proxy").VError("accept failed");
        exit(1);
    }

    inet_ntop(their_addr.ss_family, get_in_addr(reinterpret_cast<struct sockaddr *>(&their_addr)), s, sizeof(s));
    // printf("server: got connection from %s\n", s);
    VLogging.getLogger("Server Proxy").VInfo("server: got connection from {}", s);
    while (1) { // main accept() loop
        // sin_size = sizeof(their_addr);
        // new_fd = accept(sockfd, (struct sockaddr *)&their_addr, &sin_size);
        // if (new_fd == -1) {
        //     perror("accept");
        //     continue;
        // }

        // inet_ntop(their_addr.ss_family,
        //     get_in_addr((struct sockaddr *)&their_addr),
        //     s, sizeof(s));
        // printf("server: got connection from %s\n", s);

        // if (!fork()) { // this is the child process
        //     close(sockfd); // child doesn't need the listener
        //     char buf[MAXDATASIZE];

        //     if (send(new_fd, "Hello, world!", 13, 0) == -1)
        //         perror("send");
        //     int recv_bytes = 0;
        //     if ((recv_bytes = recv(new_fd, buf, MAXDATASIZE - 1, 0)) == -1)
        //         perror("recv");
        //     buf[recv_bytes] = '\0';
        //     // if recv no bytes, send data to client
        //     printf("recv_bytes = %d, revc=%s\n", recv_bytes, buf);
        //     close(new_fd);
        //     exit(0);
        // }
        close(sockfd);
        char buf[MAXDATASIZE];

        if (send(new_fd, "Hello, world!", 13, 0) == -1)
            perror("send");
        int recv_bytes = 0;
        if ((recv_bytes = recv(new_fd, buf, MAXDATASIZE - 1, 0)) == -1)
            perror("recv");
        buf[recv_bytes] = '\0';
        // if recv no bytes, send data to client
        printf("recv_bytes = %d, revc=%s\n", recv_bytes, buf);

        // close(new_fd);  // parent doesn't need this
    }
}