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
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());   // <---- Add this line to print IP
    Serial.print("Gateway IP: ");
    Serial.println(WiFi.gatewayIP()); // <---- Add this line to print Gateway IP
    
}

void GigaComms::sendUDP(const char* message, const IPAddress& ip) {
    udp.beginPacket(ip, SERVER_PORT);
    udp.write(message);
    udp.endPacket();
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
        Serial.print("Connecting to AP...\n");
    }

    Serial.println("");
    Serial.println("WiFi connected");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());   // <---- Add this line here
    Serial.print("Gateway IP: ");
    Serial.println(WiFi.gatewayIP()); // <---- And here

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
