#pragma once

#include <string>
#include <mutex>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/un.h>
#include <unistd.h>
#include <stdexcept>


#include "RoboCupGameControlData.h"
#include "team_communication_msg.h"
#include "utils/print.h"


class Brain; // 向前声明

using namespace std;


class BrainCommunication
{
public:
    BrainCommunication(Brain *argBrain);
    ~BrainCommunication();
    
    void initCommunication();
    void setGameControllerSource(const std::string &source);

private:
    Brain *brain;

    void initGameControllerUnicast();
    std::thread _gamecontrol_unicast_thread;
    void unicastToGameController();
    void clearupGameControllerUnicast();
    bool _unicast_gamecontrol_flag = false;
    int _gc_send_socket = -1;
    sockaddr_in _gcsaddr{};
    std::mutex _gc_address_mutex;
    bool _gc_address_valid = false;
    bool _gc_fixed_address = false;
    RoboCupGameControlReturnData gc_return_data;
    // 1 Hz, in [0.5, 2.0] Hz range required by GameController-master/README.md.
    // DO NOT change without re-checking the rule range.
    static constexpr int BROADCAST_GAME_CONTROL_INTERVAL_MS = 1000;

    const char* MULTICAST_ADDR = "239.255.255.250"; // 组播地址
    int _discovery_msg_id = 0;

    void initDiscoveryBroadcast();
    void clearupDiscoveryBroadcast();
    void broadcastDiscovery();
    std::thread _discovery_broadcast_thread;
    bool _broadcast_discovery_flag = false;
    int _discovery_send_socket = -1;
    int _discovery_udp_port = 0;
    sockaddr_in _saddr;
    static constexpr int BROADCAST_DISCOVERY_INTERVAL_MS = 1000;


    void initDiscoveryReceiver();
    void clearupDiscoveryReceiver();
    void spinDiscoveryReceiver();
    bool _receive_discovery_flag = false;
    std::thread _discovery_recv_thread;
    int _discovery_recv_socket = -1;


    struct TeammateInfo {
        uint32_t ip;
        int playerId;
        rclcpp::Time lastUpdate;
    };
    std::map<uint32_t, TeammateInfo> _teammate_addresses; // playerId -> TeammateInfo
    std::mutex _teammate_addresses_mutex;
    static constexpr int TEAMMATE_TIMEOUT_MS = 20 * 1000; // 20秒超时
    
    void cleanupExpiredTeammates();

    void initCommunicationUnicast();
    void clearupCommunicationUnicast();
    void unicastCommunication();
    int _team_communication_msg_id = 0;
    bool _unicast_communication_flag = false;
    std::thread _unicast_thread;
    int _unicast_socket = -1;
    int _unicast_udp_port = 0;
    sockaddr_in _unicast_saddr;
    rclcpp::Time _last_team_msg_time;
    // Tick rate of the team-comms thread. The configured interval is checked
    // on each tick while the game state is Ready/Set/Playing.
    static constexpr int UNICAST_INTERVAL_MS = 100;

    // Dynamic-rate budget bands. The base interval, maximum interval, and hard
    // reserve are configurable; these two shared-budget thresholds define where
    // the exponential slowdown begins and where it reaches the configured max.
    static constexpr int DYNAMIC_START_BUDGET = 3000;
    static constexpr int DYNAMIC_MAX_RATE_BUDGET = 1500;
    static constexpr int BUDGET_STALE_TIMEOUT_MS = 2000;

    // Effective enable-comm gate: config->enableCom AND we are not currently
    // serving a penalty. When penalized the robot MUST stop sending AND ignore
    // incoming teammate messages (treat as if enableCom were false).
    bool selfPenalized() const;


    void initCommunicationReceiver();
    void clearupCommunicationReceiver();
    void spinCommunicationReceiver();
    bool _receive_communication_flag = false;
    std::thread _communication_recv_thread;
    int _communication_recv_socket = -1;
    int _communication_recv_port = 0;
};
