#ifndef SLAMBOT_SERIAL__STM32_COMMS_HPP_
#define SLAMBOT_SERIAL__STM32_COMMS_HPP_

#include <libserial/SerialPort.h>

#include <array>
#include <sstream>
#include <stdexcept>
#include <string>

// Protocol (wheel order is always FR BR BL FL):
//   "r\r"                  -> "OK\r\n"             zero the encoder totals
//   "e\r"                  -> "fr br bl fl\r\n"    encoder totals
//   "m fr br bl fl\r"      -> "OK\r\n"             targets, counts per control loop
class Stm32Comms
{
public:
  void connect(const std::string & device, int baud_rate, int timeout_ms)
  {
    timeout_ms_ = timeout_ms;
    serial_.Open(device);
    serial_.SetBaudRate(to_baud(baud_rate));
  }

  void disconnect() { serial_.Close(); }

  bool connected() { return serial_.IsOpen(); }

  // Returns the reply line, or an empty string on timeout
  std::string send_msg(const std::string & msg)
  {
    serial_.FlushIOBuffers();
    serial_.Write(msg);
    std::string response;
    try {
      serial_.ReadLine(response, '\n', timeout_ms_);
    } catch (const LibSerial::ReadTimeout &) {
      return "";
    }
    return response;
  }

  // Leaves values untouched and returns false if the reply is missing or malformed
  bool read_encoder_values(std::array<int, 4> & values)
  {
    std::istringstream in(send_msg("e\r"));
    std::array<int, 4> parsed{};
    for (int & v : parsed) {
      if (!(in >> v)) {
        return false;
      }
    }
    values = parsed;
    return true;
  }

  bool set_motor_values(int fr, int br, int bl, int fl)
  {
    std::ostringstream out;
    out << "m " << fr << " " << br << " " << bl << " " << fl << "\r";
    return !send_msg(out.str()).empty();
  }

  bool reset_encoders() { return !send_msg("r\r").empty(); }

private:
  static LibSerial::BaudRate to_baud(int baud_rate)
  {
    switch (baud_rate) {
      case 9600: return LibSerial::BaudRate::BAUD_9600;
      case 57600: return LibSerial::BaudRate::BAUD_57600;
      case 115200: return LibSerial::BaudRate::BAUD_115200;
      case 230400: return LibSerial::BaudRate::BAUD_230400;
      default: throw std::invalid_argument("unsupported baud rate");
    }
  }

  LibSerial::SerialPort serial_;
  int timeout_ms_ = 1000;
};

#endif  // SLAMBOT_SERIAL__STM32_COMMS_HPP_
