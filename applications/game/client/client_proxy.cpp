#include "client_proxy.h"
#include "logger/logger.h"

#include <errno.h>
#include <netdb.h>
#include <netinet/in.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <arpa/inet.h>
#include <thread>

#define PORT(port) #port // the port client will be connecting to

#define MAXDATASIZE 100 // max number of bytes we can get at once

// get sockaddr, IPv4 or IPv6:
void *get_in_addr(struct sockaddr *sa) {
    if (sa->sa_family == AF_INET) {
        return &(((struct sockaddr_in *)sa)->sin_addr);
    }

    return &(((struct sockaddr_in6 *)sa)->sin6_addr);
}

ClientProxy::ClientProxy(const std::string &hostname, int port) : _host_name(hostname), _port(port) {
    int numbytes;
    char buf[MAXDATASIZE];
    struct addrinfo hints, *servinfo, *p;
    int status;
    char s[INET6_ADDRSTRLEN];

    memset(&hints, 0, sizeof hints);
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;

    if ((status = getaddrinfo(_host_name.data(), PORT(_port), &hints, &servinfo)) != 0) {
        // fprintf(stderr, "getaddrinfo: %s\n", gai_strerror(rv));
        VLogging.getLogger("Server Proxy").VError("getaddr info error {}", gai_strerror(status));
        return;
    }

    // loop through all the results and connect to the first we can
    for (p = servinfo; p != NULL; p = p->ai_next) {
        if ((sockfd = socket(p->ai_family, p->ai_socktype, p->ai_protocol)) == -1) {
            // perror("client: socket");
            VLogging.getLogger("Server Proxy").VError("client: socket");
            continue;
        }

        if (connect(sockfd, p->ai_addr, p->ai_addrlen) == -1) {
            close(sockfd);
            // perror("client: connect");
            VLogging.getLogger("Server Proxy").VError("client: connect");
            continue;
        }

        break;
    }

    if (p == NULL) {
        // fprintf(stderr, "client: failed to connect\n");
        VLogging.getLogger("Server Proxy").VError("client: failed to connect");
        return;
    }

    inet_ntop(p->ai_family, get_in_addr((struct sockaddr *)p->ai_addr), s, sizeof s);
    // printf("client: connecting to %s\n", s);
    VLogging.getLogger("Server Proxy").VInfo("client: connecting to {}", s);

    freeaddrinfo(servinfo); // all done with this structure

    // dummy player for test
    dummy_player = std::make_unique<Player>("dummy");
}

bool ClientProxy::login(const std::string &client_name) {
    player_copy = std::make_unique<Player>(client_name);
    return true;
}

void ClientProxy::pickHero(const std::string &client_name, HeroType type) { player_copy->pickHero(type); }

std::vector<SkillType> ClientProxy::fetchSkill(const std::string &client_name) {
    return SkillCardPool::instance().fetchSkill(player_copy.get());
}

void ClientProxy::pickSkill(const std::string &client_name, SkillType type) { player_copy->pickSill(type); }

void ClientProxy::competitionBegin(const std::string &client_name) {}

void ClientProxy::closeProxy() { close(sockfd); }

void ClientProxy::sendRequest(const std::string &data) {
    int send_bytes;
    int total_bytes = data.length();
    while (total_bytes > 0) {
        if ((send_bytes = send(sockfd, data.data(), data.length(), 0)) == -1) {
            VLogging.getLogger("Server Proxy").VInfo("send");
            exit(1);
        }
        total_bytes -= send_bytes;
    }
}

void ClientProxy::recieveData(std::string &data) {
    int recv_bytes = 0;
    while (!recv_bytes) {
        char buf[MAXDATASIZE];
        if ((recv_bytes = recv(sockfd, buf, MAXDATASIZE - 1, 0)) == -1) {
            // perror("recv");
            VLogging.getLogger("Server Proxy").VInfo("recv");
            exit(1);
        }
        buf[recv_bytes] = '\0';
        data += std::string(buf);
    }
}

ClientProxy::~ClientProxy() {}