#ifndef GIGACOMMS_H
#define GIGACOMMS_H

#include <Arduino.h>
#include <WiFi.h>

class GigaComms {
public:
    // Constructor
    GigaComms();

    // Begin UDP communication
    void beginUDP();

    // Connect to access point
    void connectToAP(const char* boardName);

    // Send UDP message
    void sendUDP(const char* message, const IPAddress& ip);

    // Send UDP message to laptop
    void sendUDP_laptop(const char* message, const IPAddress& ip);

    // Receive UDP message
    String receiveUDP();


private:
    const char* AP_SSID = "GigaCommAP";
    const char* AP_PASSWORD = "password123";
    const unsigned int SERVER_PORT = 80;
    const int BUFFER_SIZE = 256;
};

#endif
