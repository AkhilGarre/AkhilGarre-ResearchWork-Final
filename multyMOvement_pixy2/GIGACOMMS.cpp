#include "GIGACOMMS.h"
#include <WiFi.h>
#include <WiFiUdp.h>

WiFiUDP udp;

GigaComms::GigaComms() {}

void GigaComms::beginUDP() {
    Serial.begin(115200);
    WiFi.beginAP(AP_SSID, AP_PASSWORD);
    while (WiFi.status() != WL_AP_CONNECTED) {
        delay(1000);
        Serial.println("Setting up AP...");
    }
    Serial.println("Access Point set up.");

    udp.begin(SERVER_PORT);

    Serial.println("WiFi connected");
    Serial.println("IP address: ");
    Serial.println(WiFi.localIP());
    Serial.print("MAC Address: ");
    Serial.println(WiFi.macAddress());
}

void GigaComms::sendUDP(const char* message, const IPAddress& ip) {
    Serial.println(message);
    udp.beginPacket(ip, SERVER_PORT);
    udp.write(message);
    bool success = udp.endPacket();
}

void GigaComms::sendUDP_laptop(const char* message, const IPAddress& ip) {
    udp.beginPacket(ip, SERVER_PORT);
    udp.write(message);
    udp.endPacket();
}

void GigaComms::connectToAP(const char* boardName) {
    WiFi.begin(AP_SSID, AP_PASSWORD);

    while (WiFi.status() != WL_CONNECTED) {
        delay(1000);
        Serial.print(".");
    }

    Serial.println("");
    Serial.println("WiFi connected");
    Serial.println("IP address: ");
    Serial.println(WiFi.localIP());

    udp.begin(SERVER_PORT);

    String connectionMessage = " -c " + WiFi.localIP().toString() + " " + boardName;
    sendUDP(connectionMessage.c_str(), WiFi.gatewayIP());
}

//To Handel buffer overflows
String GigaComms::receiveUDP() {
    char packetBuffer[BUFFER_SIZE];
    int packetSize = udp.parsePacket();
    
    if (packetSize) {
        int len = udp.read(packetBuffer, BUFFER_SIZE - 1); // Read up to BUFFER_SIZE - 1 characters
        if (len > 0) {
            packetBuffer[len] = '\0'; // Null-terminate the string
            return String(packetBuffer);
        }
    }
    return "";
}


/*
String GigaComms::receiveUDP() {
    int packetSize = udp.parsePacket();
    if (packetSize) {
        char packetBuffer[BUFFER_SIZE];
        udp.read(packetBuffer, BUFFER_SIZE);
        return String(packetBuffer);
    }
    return "";
} */
