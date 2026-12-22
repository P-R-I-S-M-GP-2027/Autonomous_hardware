#include "autonomous_hardware/motor_driver.hpp"

#include <cctype>
#include <chrono>
#include <exception>
#include <iostream>
#include <sstream>
#include <thread>

namespace autonomous_hardware
{

namespace
{

std::string trim_whitespace(std::string value)
{
    while (!value.empty() &&
           std::isspace(static_cast<unsigned char>(value.back())))
    {
        value.pop_back();
    }

    std::size_t first = 0;
    while (first < value.size() &&
           std::isspace(static_cast<unsigned char>(value[first])))
    {
        ++first;
    }

    return value.substr(first);
}

}  // namespace

MotorDriver::~MotorDriver()
{
    close();
}

bool MotorDriver::setup(
    const std::string & serial_device,
    int32_t baud_rate,
    int32_t timeout_ms,
    bool require_handshake)
{
    timeout_ms_ = timeout_ms;

    if (timeout_ms <= 0)
    {
        std::cerr << "Invalid serial timeout." << std::endl;
        return false;
    }

    LibSerial::BaudRate libserial_baud;
    if (baud_rate == 115200)
    {
        libserial_baud = LibSerial::BaudRate::BAUD_115200;
    }
    else if (baud_rate == 57600)
    {
        libserial_baud = LibSerial::BaudRate::BAUD_57600;
    }
    else
    {
        std::cerr << "Unsupported baud rate: " << baud_rate << std::endl;
        return false;
    }

    try
    {
        if (serial_port_.IsOpen())
        {
            serial_port_.Close();
        }

        serial_port_.Open(serial_device);
        serial_port_.SetBaudRate(libserial_baud);
        serial_port_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
        serial_port_.SetParity(LibSerial::Parity::PARITY_NONE);
        serial_port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
        serial_port_.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);

        serial_port_.SetDTR(false);
        serial_port_.SetRTS(false);
        serial_port_.FlushIOBuffers();

        std::this_thread::sleep_for(std::chrono::seconds(2));
        serial_port_.FlushIOBuffers();

        if (require_handshake)
        {
            // Allow sensor initialization at boot without extending the control-loop timeout.
            std::string response;
            timeout_ms_ = 1000;
            for (int attempt = 0; attempt < 12; ++attempt)
            {
                if (attempt > 0)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    serial_port_.FlushInputBuffer();
                }
                response = trim_whitespace(send_msg("b"));
                if (response == std::to_string(baud_rate))
                {
                    break;
                }
            }
            timeout_ms_ = timeout_ms;
            if (response != std::to_string(baud_rate))
            {
                std::cerr
                    << "ESP32 startup handshake failed. Expected "
                    << baud_rate << ", received: " << response << std::endl;
                serial_port_.Close();
                return false;
            }
        }
    }
    catch (const std::exception & e)
    {
        std::cerr << "Serial setup failed: " << e.what() << std::endl;
        if (serial_port_.IsOpen())
        {
            serial_port_.Close();
        }
        return false;
    }

    return serial_port_.IsOpen();
}

bool MotorDriver::is_connected() const
{
    return serial_port_.IsOpen();
}

void MotorDriver::send_empty_msg()
{
    send_msg("");
}

bool MotorDriver::read_encoder_values(Encoders & encoders)
{
    const std::string response = send_msg("e");
    if (response.empty())
    {
        return false;
    }

    std::istringstream stream(response);
    int32_t left_encoder = 0;
    int32_t right_encoder = 0;

    if (!(stream >> left_encoder >> right_encoder))
    {
        std::cerr << "Invalid encoder response: " << response << std::endl;
        return false;
    }

    std::string extra;
    if (stream >> extra)
    {
        std::cerr << "Unexpected data in encoder response: "
                  << response << std::endl;
        return false;
    }

    encoders[0] = left_encoder;
    encoders[1] = right_encoder;
    return true;
}

void MotorDriver::write_msg(const std::string & message)
{
    if (!serial_port_.IsOpen())
    {
        return;
    }

    serial_port_.Write(message + '\r');
}

bool MotorDriver::set_motor_values(int left_value, int right_value)
{
    std::ostringstream stream;
    stream << "m " << left_value << " " << right_value;
    return trim_whitespace(send_msg(stream.str())) == "OK";
}

void MotorDriver::set_pid_values(float kp, float kd, float ki, float ko)
{
    std::ostringstream stream;
    stream << "u " << kp << ":" << kd << ":" << ki << ":" << ko;
    send_msg(stream.str());
}

std::string MotorDriver::send_msg(const std::string & message)
{
    if (!serial_port_.IsOpen())
    {
        std::cerr << "Cannot send message: serial port is closed." << std::endl;
        return "";
    }

    try
    {
        serial_port_.Write(message + '\r');
        std::string response;
        serial_port_.ReadLine(response, '\n', timeout_ms_);
        return response;
    }
    catch (const LibSerial::ReadTimeout &)
    {
        std::cerr << "Response timeout for command: " << message << std::endl;
        return "";
    }
    catch (const std::exception & e)
    {
        std::cerr << "Serial communication error: " << e.what() << std::endl;
        return "";
    }
}

void MotorDriver::close()
{
    if (serial_port_.IsOpen())
    {
        try
        {
            serial_port_.Close();
        }
        catch (const std::exception & e)
        {
            std::cerr << "Error closing serial port: " << e.what() << std::endl;
        }
    }
}

}  // namespace autonomous_hardware
