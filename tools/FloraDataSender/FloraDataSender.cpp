#include <boost/asio.hpp>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <chrono>

int main() {
    try {
        // Configure serial port (replace "COM3" with your Flora's port)
        boost::asio::io_context io_context;
        boost::asio::serial_port port(io_context);
        port.open("COM8"); // Check Arduino IDE's Tools > Port
        port.set_option(boost::asio::serial_port_base::baud_rate(9600));
        port.set_option(boost::asio::serial_port_base::character_size(8));
        port.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
        port.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));

        // Open text file
        std::ifstream file("D:\\Projects\\data.txt"); // Adjust path if needed
        if (!file.is_open()) {
            std::cerr << "Error: Cannot open data.txt" << std::endl;
            return 1;
        }

        // Read and send each line
        std::string line;
        while (std::getline(file, line)) {
            line += "\n"; // Add newline for Flora's Serial.readStringUntil('\n')
            boost::asio::write(port, boost::asio::buffer(line));
            std::cout << "Sent: " << line;
            std::this_thread::sleep_for(std::chrono::milliseconds(100)); // Delay to prevent buffer overflow
        }

        // Clean up
        file.close();
        port.close();
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    std::cout << "Finished sending data" << std::endl;
    return 0;
}