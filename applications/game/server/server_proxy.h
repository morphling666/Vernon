#ifndef SERVER_PROXY_H
#define SERVER_PROXY_H

#include "../player.h"

class ServerProxy {
public:
    ServerProxy();
    int sendRequest();
    int recieve();

protected:
    int sockfd;
    int new_fd;
};

#endif