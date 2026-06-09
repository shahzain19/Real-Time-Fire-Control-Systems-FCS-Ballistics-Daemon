#include "TacticalTelemetryServer.hpp"
#include <iostream>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <sstream>

TacticalTelemetryServer::TacticalTelemetryServer(int listen_port, int broadcast_port, FireControlSystem& fcs_engine, const Projectile& p)
    : fcs(fcs_engine), reference_projectile(p) {
    
    // 1. Setup Incoming UDP Listener Socket
    server_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (server_fd < 0) {
        std::cerr << "[-] Error creating inbound telemetry socket.\n";
        exit(EXIT_FAILURE);
    }

    std::memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY; // Listen on all local interfaces
    server_addr.sin_port = htons(listen_port);

    if (bind(server_fd, (const struct sockaddr*)&server_addr, sizeof(server_addr)) < 0) {
        std::cerr << "[-] Inbound telemetry port binding failed.\n";
        exit(EXIT_FAILURE);
    }

    // 2. Setup Outbound UDP Broadcasting Socket (For solutions output)
    broadcast_fd = socket(AF_INET, SOCK_DGRAM, 0);
    std::memset(&client_broadcast_addr, 0, sizeof(client_broadcast_addr));
    client_broadcast_addr.sin_family = AF_INET;
    client_broadcast_addr.sin_addr.s_addr = inet_addr("127.0.0.1"); // Sending to local frontend display
    client_broadcast_addr.sin_port = htons(broadcast_port);

    std::cout << "[+] Telemetry Daemon initialized. Listening on UDP:" << listen_port 
              << " | Broadcasting on UDP:" << broadcast_port << "\n";
}

TacticalTelemetryServer::~TacticalTelemetryServer() {
    close(server_fd);
    close(broadcast_fd);
}

std::string TacticalTelemetryServer::extract_xml_attribute(const std::string& xml, const std::string& attr_name) {
    std::string key = attr_name + "=\"";
    size_t start = xml.find(key);
    if (start == std::string::npos) return "";
    start += key.length();
    size_t end = xml.find("\"", start);
    if (end == std::string::npos) return "";
    return xml.substr(start, end - start);
}

void TacticalTelemetryServer::start_daemon() {
    char buffer[2048];
    sockaddr_in sender_addr;
    socklen_t sender_len = sizeof(sender_addr);

    std::cout << "[*] Daemon spinning up target validation tracking loops...\n\n";

    while (true) {
        // Blocks natively on network packet arrival
        ssize_t bytes_received = recvfrom(server_fd, buffer, sizeof(buffer) - 1, 0,
                                          (struct sockaddr*)&sender_addr, &sender_len);
        if (bytes_received < 0) continue;

        buffer[bytes_received] = '\0';
        std::string cot_packet(buffer);

        // Core CoT packets pass coordinates inside '<point lat="..." lon="..." hae="..." />' blocks
        // For our flat-plane physics model, we treat Longitude as X downrange and Latitude as Z crosswind
        std::string lat_str = extract_xml_attribute(cot_packet, "lat");
        std::string lon_str = extract_xml_attribute(cot_packet, "lon");
        std::string uid = extract_xml_attribute(cot_packet, "uid");

        if (lat_str.empty() || lon_str.empty()) continue; // Malformed packet or non-point signature

        // Convert parsed strings to raw positions relative to weapon at (0,0,0)
        // Note: Real CoT uses coordinate pairs; we map them to our internal flat metrics for parity
        double target_x = std::stod(lon_str); 
        double target_z = std::stod(lat_str);
        Vector3 target_pos = { target_x, 0.0, target_z };

        std::cout << "\n[!] ALERT: Incoming Telemetry Packet Recieved from Target UID: [" << uid << "]\n";
        std::cout << "    -> Parsed Position Array: [Range X: " << target_x << "m, Drift Z: " << target_z << "m]\n";
        std::cout << "    -> Handing vector state to internal Secant solver...\n";

        // Compute Solution
        FiringSolution solution = fcs.solve_target(reference_projectile, target_pos);

        // Package output telemetry JSON payload string
        std::stringstream out_stream;
        if (solution.solution_found) {
            out_stream << "{\"uid\":\"" << uid << "\",\"status\":\"LOCKED\""
                       << ",\"elevation\":" << solution.launch_elevation_deg
                       << ",\"azimuth\":" << solution.launch_azimuth_deg
                       << ",\"tof\":" << solution.flight_time_sec
                       << ",\"cep\":" << solution.miss_distance_meters << "}";
            std::cout << "    [+] SOLUTION GENERATED. Expected CEP: " << solution.miss_distance_meters << "m\n";
        } else {
            out_stream << "{\"uid\":\"" << uid << "\",\"status\":\"OUT_OF_RANGE\"}";
            std::cout << "    [-] SOLUTION FAILED: Outside valid kinematic performance parameters.\n";
        }

        std::string response = out_stream.str();
        
        // Broadcast solution frame over socket to frontend
        sendto(broadcast_fd, response.c_str(), response.length(), 0,
               (const struct sockaddr*)&client_broadcast_addr, sizeof(client_broadcast_addr));
    }
}