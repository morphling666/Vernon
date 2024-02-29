#ifndef CLIENT_PROXY_H
#define CLIENT_PROXY_H

#include "../player.h"

#include <string>
#include <thread>

class ClientProxy {
public:
    ClientProxy(const std::string &hostname, int port);
    bool login(const std::string &client_name);
    void pickHero(const std::string &client_name, HeroType type);
    std::vector<SkillType> fetchSkill(const std::string &client_name);
    void pickSkill(const std::string &client_name, SkillType type);
    void competitionBegin(const std::string &client_name);
    void sendRequest(const std::string &data);
    void recieveData(std::string &data);
    void closeProxy();
    ~ClientProxy();

protected:
    std::unique_ptr<Player> player_copy;
    std::unique_ptr<Player> dummy_player;
    std::string _host_name;
    std::thread receiver;
    int _port;
    int sockfd;
};

#endif