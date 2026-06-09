#pragma once
#include "FireControlSystem.hpp"
#include <string>
#include <netinet/in.h>

class TacticalTelemetryServer {
private:
    int server_fd;
    int broadcast_fd;
    sockaddr_in server_addr;
    sockaddr_in client_broadcast_addr;
    FireControlSystem& fcs;
    Projectile reference_projectile;

    // Lightweight non-regex string scanner to parse CoT fields without heavy overhead
    std::string extract_xml_attribute(const std::string& xml, const std::string& attr_name);

public:
    TacticalTelemetryServer(int listen_port, int broadcast_port, FireControlSystem& fcs_engine, const Projectile& p);
    ~TacticalTelemetryServer();

    // Starts the infinite event daemon loop
    void start_daemon();
};