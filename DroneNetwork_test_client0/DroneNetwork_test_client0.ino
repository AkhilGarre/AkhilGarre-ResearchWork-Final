/*
   07/15/24
   Mohammad N Hasan & Akhil Garre

** Objective: 
** This test is performed with two Drone
** AP Drone & Client0
** AP Drone: Once Gided mode is active, AP Drone will go to the IDEL loacation 
   and look 
   for predefined objects. Once boject/s detected It will send the data to 
   client0 (Asyn.)
** Client0: Once Gided mode active, client0 drone will go to a IDEL location 
   and wait for messages from the AP Drone. Based on the received message, 
   if red(sig 1) block detected it will move 4m towards the west. If blue(sig 2)
   block detected it will move 4m towards the east.
** 
*/

// ** Client 0 **
#include <MAVLink.h>
#include <SPI.h>
#include <Pixy2.h>
#include "GIGACOMMS.h"
#include "WiFi.h"

Pixy2 pixy;
GigaComms comm;

IPAddress ip(192, 168, 3, 2); // Client0 IP address
IPAddress gateway(192, 168, 3, 1); // Gateway IP address
IPAddress subnet(255, 255, 255, 0); // Subnet mask

//message format: 3:1/3/4/   
IPAddress APDrone(192, 168, 3, 1);  
IPAddress Client1(192, 168, 3, 3);
//IPAddress laptopIP(192, 168, 3, 2);

//String laptopMsg = "";
bool Guided = false;
//bool Stabilize = false;
bool reachedDestination = false;

const double idealLat = 35.30937794; // Ideal latitude
const double idealLon = -80.74190005; // Ideal longitude
const float hoverAltitude = 3.0; // Hover altitude in meters

// Variables to store battery voltage information
float battery_voltage = 0.0;
float battery_remaining = 0.0;

void setup() {
  Serial.begin(115200);
  delay(1000); // Let Serial stabilize
  Serial.println("Client booting...");

  Serial1.begin(57600);
  pixy.init();  // If this crashes, we’ll comment it out next test

  Serial.println("Calling connectToAP...");
  comm.connectToAP("GigaCommAP"); // Make sure this accepts only 1 param

  Serial.println("Back from connectToAP()");
  Serial.println("Client ready.");

  Serial.println("Setup done.");
  Serial.print("MAC Address: ");
  Serial.println(WiFi.macAddress());
}

void loop() {
  Mav_Request_Data();

  String receivedMessage = comm.receiveUDP();
  if (receivedMessage.length() > 0) {
      Serial.print("Received: ");
      Serial.println(receivedMessage);
      if (receivedMessage.startsWith("Update Notifications")) {
        pixy.ccc.getBlocks();
        const char* status = (pixy.ccc.numBlocks > 0)
            ? "Pixy block detected"
            : "No Pixy blocks detected";

        comm.sendUDP((String("Drone 2: ") + status).c_str(), APDrone);
      }
  }
  
  if (Serial1.available()) {
    mavlink_message_t msg;
    mavlink_status_t status;
    String laptopMsg = "";

    // Initialize message before using it
    memset(&msg, 0, sizeof(msg));

    while (Serial1.available()) {
      uint8_t c = Serial1.read();
      String laptopMsg = "";
      if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
        if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
          mavlink_heartbeat_t heartbeat;
          mavlink_msg_heartbeat_decode(&msg, &heartbeat);
          Guided = (heartbeat.custom_mode == 4);
          //Stabilize = (heartbeat.custom_mode == 0);
          if(Guided){
            Serial.println("Guided Mode is active!");
          }
          /*
          if(Stabilize){
            Serial.println("Stabilize mode is active!");
            reachedDestination = false;
          }*/
          
        }
       /*if (msg.msgid == MAVLINK_MSG_ID_BATTERY_STATUS){
          mavlink_battery_status_t battery_status;
          mavlink_msg_battery_status_decode(&msg, &battery_status);

          // Extract battery voltage and remaining percentage
          battery_voltage = battery_status.voltages[0] / 1000.0; // Voltage in Volts
          battery_remaining = battery_status.battery_remaining; // Remaining battery percentage

          // Print battery information
          Serial.print("Battery Voltage: ");
          Serial.print(battery_voltage);
          Serial.print(" V \n");
          laptopMsg += "C_Bat_Vol: " + String(battery_voltage) + " V \n";
          comm.sendUDP_laptop(laptopMsg.c_str(), laptopIP);
          //laptopMsg += "Battery Voltage: " + String(battery_voltage) + " V \n";
          //Serial.print(battery_remaining);
          //Serial.println(" %");
        }
        */
        if (msg.msgid == MAVLINK_MSG_ID_GPS_RAW_INT) {
          mavlink_gps_raw_int_t gps_raw;
          mavlink_msg_gps_raw_int_decode(&msg, &gps_raw);

          //Serial.println((gps_raw.lat / 1E7), 8);
          //Serial.println((gps_raw.lon / 1E7), 8);
          //Serial.println("Satellites: " + String(gps_raw.satellites_visible));
          //Serial.println("---------------------------");
          //laptopMsg += String(gps_raw.lat / 1E7, 8) + "\n" + String(gps_raw.lon / 1E7, 8) + "\n" + "Satellites: " + String(gps_raw.satellites_visible) + "\n---------------------------\n";
          //laptopMsg += String((gps_raw.lat / 1E7), 8) + "\n" + String((gps_raw.lat / 1E7), 8) + "\n" + "Satellites: " + String(gps_raw.satellites_visible) += "\n---------------------------\n";

          //Serial.println(laptopMsg);
          //comm.sendUDP_laptop(laptopMsg.c_str(), laptopIP);

          //double currentLat = gps_raw.lat;
          //double currentLon = gps_raw.lon;

          //callAPDrone(currentLat, currentLon); //test code

          double currentLat = gps_raw.lat / 1E7;
          double currentLon = gps_raw.lon / 1E7;

          if (Guided && !reachedDestination) {
            moveDroneToIdealLocation();
            comm.receiveUDP();
            String msg= "Guided Mode Active!";
            //delay(10000);
            //comm.sendUDP_laptop(msg.c_str(), laptopIP);
            //callAPDrone(currentLat * 1E7, currentLon * 1E7);
            if (isAtIdealLocation(currentLat, currentLon)) {
              //reachedDestination = true;
              callAPDrone(currentLat * 1E7, currentLon * 1E7);
            }
          }
        }
      }
    }
  }
}

  void Mav_Request_Data() {
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_request_data_stream_pack(2, 200, &msg, 1, 0, MAV_DATA_STREAM_ALL, 1, 1);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    Serial1.write(buf, len);
  }

  void moveDroneToIdealLocation() {
    sWaypoint(idealLat, idealLon, hoverAltitude);
  }

  bool isAtIdealLocation(double currentLat, double currentLon) {
    const double threshold = 0.000025; // Adjust as needed  0.000025 = 1 m
    return (fabs(currentLat - idealLat) < threshold) && (fabs(currentLon - idealLon) < threshold);
  }

  void processPixy2Input() {
    pixy.ccc.getBlocks();
    //String pixyData = "";
    //pixyData = "Blocks: " + String(pixy.ccc.getBlocks());
    if (pixy.ccc.numBlocks) {
      for (int i = 0; i < pixy.ccc.numBlocks; i++) {
        if (pixy.ccc.blocks[i].m_signature == 1) { // Assuming signature 1 is red
          //pixyData += "Sig: " + String(pixy.ccc.blocks[i].m_signature);
          reachedDestination = true;
          moveDrone(0, -4); // Move west by 4 meters
          String message = "Pixy Block Detected By Drone 2(M2): Sig = " + String(pixy.ccc.blocks[i].m_signature);
          IPAddress serverIP(192, 168, 3, 1); 
          comm.sendUDP(message.c_str(), serverIP);
          IPAddress client1IP(192, 168, 3, 3); 
          comm.sendUDP(message.c_str(), client1IP);
        } else if (pixy.ccc.blocks[i].m_signature == 2) { // Assuming signature 2 is blue
          //pixyData += " Sig: " + String(pixy.ccc.blocks[i].m_signature);
          reachedDestination = true;
          moveDrone(0, 4); // Move east by 4 meters
          String message = "Pixy Block Detected By Drone 2(M2): Sig = " + String(pixy.ccc.blocks[i].m_signature);
          IPAddress serverIP(192, 168, 3, 1); 
          comm.sendUDP(message.c_str(), serverIP);
          IPAddress client1IP(192, 168, 3, 3); 
          comm.sendUDP(message.c_str(), client1IP);
        }
      }
      //comm.sendUDP_laptop(pixyData.c_str(), laptopIP);
    } /*else {
      landDrone(); // Land if no color detected
    }*/
  }

  void moveDrone(int32_t north, int32_t east) {
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    int32_t lat = idealLat * 1E7; // Use ideal latitude
    int32_t lon = idealLon * 1E7 + east * 1E7 / (111111 * cos(idealLat * M_PI / 180));
    int32_t alt = hoverAltitude; // Maintain hover altitude

    mavlink_msg_set_position_target_global_int_pack(1, 200, &msg, millis(), 1, 1, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
      0b0000111111111000, lat, lon, alt, 0, 0, 0, 0, 0, 0, 0, 0);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    Serial1.write(buf, len);
  }

  void landDrone() {
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_command_long_pack(1, 200, &msg, 1, 1, MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    Serial1.write(buf, len);
  }

  void sWaypoint(double lat, double lon, float alt) {
    int32_t x = lat * 1E7;
    int32_t y = lon * 1E7;
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_set_position_target_global_int_pack(1, 200, &msg, millis(), 1, 1, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
      0b0000111111111000, x, y, alt, 0, 0, 0, 0, 0, 0, 0, 0);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    Serial1.write(buf, len);
  }

  //MOves AP drone East or West
  void moveAPDrone(){
    pixy.ccc.getBlocks();
    //String pixyData = "";
    //pixyData = "Blocks: " + String(pixy.ccc.getBlocks());
    if (pixy.ccc.numBlocks) {
      for (int i = 0; i < pixy.ccc.numBlocks; i++) {
        if (pixy.ccc.blocks[i].m_signature == 1) { // Assuming signature 1 is red
          //pixyData += "Sig: " + String(pixy.ccc.blocks[i].m_signature);
          reachedDestination = true;
          Serial.println("Moving the AP drone: Red");
          comm.sendUDP("By Drone 2 sig 1 (M2)", APDrone);
          comm.sendUDP("By Drone 2 sig 1 (M2)", Client1);
        } else if (pixy.ccc.blocks[i].m_signature == 2) { // Assuming signature 2 is blue
          //pixyData += " Sig: " + String(pixy.ccc.blocks[i].m_signature);
          reachedDestination = true;
          Serial.println("Moving the AP drone: Blue");

          comm.sendUDP("By Drone 2 sig 2 (M2)", APDrone);
          comm.sendUDP("By Drone 2 sig 2 (M2)", Client1);

        }
      }
      //comm.sendUDP_laptop(pixyData.c_str(), laptopIP);
    }
  }

  //Calls the AP Drone to the GPS location
  void callAPDrone(double lat, double lon){
    pixy.ccc.getBlocks();
    //String pixyData = "";
    //pixyData = "Blocks: " + String(pixy.ccc.getBlocks());
    if (pixy.ccc.numBlocks) {
      for (int i = 0; i < 1; i++) { //Only sending the first detected block (Change later if needed)
        if (pixy.ccc.blocks[0].m_signature == 1) { // Set signature 1 to red
          //pixyData += "Sig: " + String(pixy.ccc.blocks[0].m_signature);
          reachedDestination = true;
          Serial.println("Calling the AP drone: Red");  
          comm.sendUDP((String("1,") + String(lat) + "," + String(lon)).c_str(), APDrone);
        } else if (pixy.ccc.blocks[0].m_signature == 2) { // Set signature 2 to blue
          //pixyData += "Sig: " + String(pixy.ccc.blocks[i].m_signature);
          reachedDestination = true;
          Serial.println("Calling the AP drone: Blue");
          comm.sendUDP((String("2,") + String(lat) + "," + String(lon)).c_str(), APDrone);
        }
      }
      //comm.sendUDP_laptop(pixyData.c_str(), laptopIP);
    }
  }

