/*
Performed with one drone
When in Guided Mode: Drone flies to a predefined GPS coordinate and moves East/West based on detected object’s signature.
*/
#include <MAVLink.h>
#include <SPI.h>
#include <Pixy2.h>
#include "GIGACOMMS.h"
#include "WiFi.h"

void Mav_Request_Data();
void processPixy2Input();
void moveDroneToIdealLocation();
bool isAtIdealLocation(double currentLat, double currentLon);
void moveDrone(int32_t north, int32_t east);
void landDrone();
void sWaypoint(float lat, float lon, float alt);

static unsigned long lastNotify = 0;
const unsigned long NOTIFY_PERIOD = 15000; // Time between

// --- Aggregation state ---
bool got2 = false, got3 = false;
String s2 = "", s3 = "";


Pixy2 pixy;
GigaComms comm;

IPAddress ip(192, 168, 3, 1); // AP IP address
IPAddress gateway(192, 168, 3, 1); // Gateway IP address
IPAddress subnet(255, 255, 255, 0); // Subnet mask

IPAddress laptopIP(192, 168, 3, 2);

//String laptopMsg = "";
bool Guided = false;
bool reachedDestination = false;

const double idealLat = 35.30934910; // Ideal latitude (Make Sure to Change)
const double idealLon = -80.73792400; // Ideal longitude (Make Sure to Change)
const float hoverAltitude = 3.0; // Hover altitude in meters

// Variables to store battery voltage information
float battery_voltage = 0.0;
float battery_remaining = 0.0;

void setup() {
  Serial.begin(115200); // For debugging
  Serial1.begin(57600); // MAVLink communication with Pixhawk
  pixy.init();
  WiFi.config(ip, gateway, subnet);
  comm.beginUDP();
  Serial.println("Ready");
}

void loop() {
  Mav_Request_Data();

  pixy.ccc.getBlocks();

  //sending messages to all drones

  if (millis() - lastNotify >= NOTIFY_PERIOD) {
  lastNotify = millis();
  Serial.println("update notifications sent");
  comm.sendUDP_laptop("Update Notifications", IPAddress(192,168,3,2)); // silent
  comm.sendUDP_laptop("Update Notifications", IPAddress(192,168,3,3)); // silent
  }


  processPixy2Input();
  if (pixy.ccc.numBlocks > 0) {
    //Serial.println("Drone 1 (M1): Pixy block detected. Sending signature via UDP... ");

    delay(2000); // prevent spamming change accordingly
  } else {
    //Serial.println("Drone 1: No Pixy blocks.");
    delay(1000);
  }
  

  String receivedMessage = comm.receiveUDP();
  if (receivedMessage.length() > 0) {
    bool isClientStatus = false;
    // 1) Capture client pixy replies
    if (receivedMessage.startsWith("Drone 3:")) {
      Serial.println("Received: " + receivedMessage);
      s3 = receivedMessage.substring(9);   
      got3 = true;
      isClientStatus = true;              
    } else if (receivedMessage.startsWith("Drone 2:")) {
      Serial.println("Received: " + receivedMessage);
      s2 = receivedMessage.substring(9);
      got2 = true;
      isClientStatus = true;              
    }

    if (got2 && got3) {
      pixy.ccc.getBlocks();
      String s1 = pixy.ccc.numBlocks ? "Pixy block detected" : "No Pixy blocks detected";
      Serial.println("Drone 1: " + s1);

      String out = "Drone 3: " + s3 + "\n"
                + "Drone 2: " + s2 + "\n"
                + "Drone 1: " + s1;

      IPAddress drone2(192,168,3,2), drone3(192,168,3,3);
      comm.sendUDP_laptop(out.c_str(), drone2);    // CHANGED to _laptop to avoid echo
      comm.sendUDP_laptop(out.c_str(), drone3);    // CHANGED to _laptop to avoid echo
      Serial.println("Message forwarded to drone 2 and 3");

      // reset for next cycle
      got2 = got3 = false; s2 = s3 = "";
      return; // done with this packet
    }

    if (!isClientStatus) {                
      Serial.print("Received: ");
      Serial.println(receivedMessage);
      IPAddress drone2(192,168,3,2), drone3(192,168,3,3);
      comm.sendUDP(receivedMessage.c_str(), drone2);
      comm.sendUDP(receivedMessage.c_str(), drone3);
      Serial.println("Message forwarded to Drone 2 and Drone 3.");
    }
  }

  if (Serial1.available()) {                             
    mavlink_message_t msg;                               
    mavlink_status_t status;                             
    String laptopMsg = "";                              

    while (Serial1.available()) {
      uint8_t c = Serial1.read();
      if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
        if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
          mavlink_heartbeat_t heartbeat;
          mavlink_msg_heartbeat_decode(&msg, &heartbeat);
          Guided = (heartbeat.custom_mode == 4);
          if (Guided) {
            Serial.println("|GUIDED Mode Active|");
          }
        }
        if (msg.msgid == MAVLINK_MSG_ID_BATTERY_STATUS){
          mavlink_battery_status_t battery_status;
          mavlink_msg_battery_status_decode(&msg, &battery_status);
          battery_voltage = battery_status.voltages[0] / 1000.0;
          battery_remaining = battery_status.battery_remaining;
          Serial.print("Battery Voltage: ");
          Serial.print(battery_voltage);
          Serial.print(" V \n");
          laptopMsg += "Battery Voltage: " + String(battery_voltage) + " V \n";
          comm.sendUDP_laptop(laptopMsg.c_str(), laptopIP);
        }
        if (msg.msgid == MAVLINK_MSG_ID_GPS_RAW_INT) {
          mavlink_gps_raw_int_t gps_raw;
          mavlink_msg_gps_raw_int_decode(&msg, &gps_raw);

          //Serial.println((gps_raw.lat / 1E7), 8);
          //Serial.println((gps_raw.lon / 1E7), 8);
          //Serial.println("Satellites: " + String(gps_raw.satellites_visible));
          //Serial.println("---------------------------");
          laptopMsg += String(gps_raw.lat / 1E7, 8) + "\n" + String(gps_raw.lon / 1E7, 8) + "\n" + "Satellites: " + String(gps_raw.satellites_visible) + "\n---------------------------\n";
          //Serial.println(laptopMsg);
          //comm.sendUDP_laptop(laptopMsg.c_str(), laptopIP);

          double currentLat = gps_raw.lat / 1E7;
          double currentLon = gps_raw.lon / 1E7;

          if (Guided && !reachedDestination) {
            moveDroneToIdealLocation();
            String msgTxt = "Guided Mode Active!";
            comm.sendUDP_laptop(msgTxt.c_str(), laptopIP);
            Serial.println("Moving to IDEL");
            processPixy2Input();
            if (isAtIdealLocation(currentLat, currentLon)) {
              processPixy2Input();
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
        String message = " " + String(pixy.ccc.blocks[i].m_signature);
        IPAddress drone2(192, 168, 3, 2); 
        //comm.sendUDP(message.c_str(), drone2);
        IPAddress drone3(192, 168, 3, 3);
        //comm.sendUDP(message.c_str(), drone3);

      } else if (pixy.ccc.blocks[i].m_signature == 2) { // Assuming signature 2 is blue
        //pixyData += " Sig: " + String(pixy.ccc.blocks[i].m_signature);
        reachedDestination = true;
        moveDrone(0, 4); // Move east by 4 meters
        String message = " " + String(pixy.ccc.blocks[i].m_signature);
        IPAddress drone2(192, 168, 3, 2); 
        //comm.sendUDP(message.c_str(), drone2);
        IPAddress drone3(192, 168, 3, 3);
        //comm.sendUDP(message.c_str(), drone3);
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

void sWaypoint(float lat, float lon, float alt) {
  int32_t x = lat * 1E7;
  int32_t y = lon * 1E7;
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  mavlink_msg_set_position_target_global_int_pack(1, 200, &msg, millis(), 1, 1, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
    0b0000111111111000, x, y, alt, 0, 0, 0, 0, 0, 0, 0, 0);
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial1.write(buf, len);
}
