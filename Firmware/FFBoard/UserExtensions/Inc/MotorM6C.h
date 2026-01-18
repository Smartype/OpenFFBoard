/*
 * MotorM6C.h
 *
 *  Created on: Jan 9, 2023
 *      Author: Yannick
 */

#ifndef USEREXTENSIONS_SRC_MOTOR_M6C_H_
#define USEREXTENSIONS_SRC_MOTOR_M6C_H_

#include "MotorDriver.h"
#include "cpp_target_config.h"
#include "Encoder.h"
#include "thread.hpp"
#include "CommandHandler.h"
#include "PersistentStorage.h"
#include "UART.h"

#ifdef MOTOR_M6C
/**
 * Requires a uart port and one GPIO output for the transceiver
 */
class MotorM6C : public MotorDriver, public Encoder,public CommandHandler,public UARTDevice{

	enum class commands : uint8_t {
    set_mode = 0xA0,
    spin = 0x64,
	};

  enum class MotorM6C_commands : uint8_t {
    crcerrors,uarterrors,torque,status,restart
  };

  struct M6C_set_mode {
    uint8_t motor_id = 1;
    uint8_t cmd = (uint8_t)(commands::set_mode);
    uint8_t pad[7] = { 0, 0, 0, 0, 0, 0 , 0 };
    uint8_t mode = 1; // current mode
		uint8_t crc = 0;
	} __attribute__((packed));

  struct M6C_spin {
    uint8_t motor_id = 1;
    uint8_t cmd = (uint8_t)(commands::spin);
    int16_t target = 0;
    uint8_t pad[2] = { 0, 0 };
    uint8_t accel = 0;
    uint8_t brake = 0;
    uint8_t pad1 = 0;
		uint8_t crc = 0;
	} __attribute__((packed));

  struct M6C_spin_reply {
    uint8_t motor_id;
    uint8_t mode;
    int16_t current;
    int16_t velocity;
    uint16_t angle;
    uint8_t faults;
		uint8_t crc;
	} __attribute__((packed));

public:
	MotorM6C(uint8_t instance);
	virtual ~MotorM6C();

	const ClassIdentifier getInfo() = 0;

	void turn(int16_t power) override;
	void stopMotor() override;
	void startMotor() override;
	Encoder* getEncoder() override;
	bool hasIntegratedEncoder() {return true;}


	int32_t getPos() override;
	void setPos(int32_t pos) override;
	EncoderType getEncoderType() override;
	uint32_t getCpr() override;

	CommandStatus command(const ParsedCommand& cmd,std::vector<CommandReply>& replies) override;
	void registerCommands();
	std::string getHelpstring(){return "RS485 M6C interface";};

	void uartRcv(char& buf); //Warning: called by interrupts!
	void sendUpdate(int16_t val1 = 0);
	void startUartTransfer(UARTPort* port,bool transmit);
	void endUartTransfer(UARTPort* port,bool transmit);

	bool getSettings();

	uint32_t getCumstat();

	bool motorReady();

	int16_t getTorque();
	int16_t getVoltage();

	void restart();

protected:
	//const OutputPin& writeEnablePin = gpMotor;

	//CRC
  //                  Result	Check	Poly	Init	RefIn	RefOut	XorOut
  // CRC-8/MAXIM-DOW  0xA1	  0xA1	0x31	0x00	true	true	  0x00
	static std::array<uint8_t,256> tableCRC8;
	static const uint8_t crcpoly = 0x31;
	static const uint8_t crc8init = 0x00;
	static bool crcTableInitialized;

	// Receive buffer
	static const uint8_t RXBUF_SIZE = 32;
	volatile char rxbuf[RXBUF_SIZE];
	volatile uint8_t rxbuf_i = 0;

	volatile uint32_t crcerrors = 0;
	int16_t lastTorque = 0;
	volatile uint32_t lastUpdateTime = 0;
	volatile uint32_t uarterrors = 0;

private:
	uint8_t address;
	void updatePosition(uint16_t value);
	void updateCurrent(int16_t value);
	void updateStatus(uint8_t value);

	uint16_t status;
	uint16_t devicetype=0;

	int32_t position = 0;
	int32_t position_offset = 0;
	uint16_t lastPosRep = 0x7fff;
  int16_t current;
	volatile bool waitingUpdate = false;
	int32_t overflows = 0;
	M6C_set_mode mode_buffer;
	M6C_spin spin_buffer;
	volatile uint32_t lastSentTime = 0;
	volatile uint32_t lastStatusTime = 0;

	static const uint32_t uartErrorTimeout = 10; //ms after a failed transfer to reset the buffer and port status
	volatile uint32_t lastTimeByteReceived = 0;
	volatile bool uartErrorOccured = false;
	void resetBuffer();

	bool prepareUartTransmit();

	bool initialized = false;
	bool hardfault = false;
	Error configError = {ErrorCode::externalConfigurationError, ErrorType::critical, "M6C device invalid configuration"};
};



/**
 * Instance 1
 */
class MotorM6C1 : public MotorM6C{
private:
	static bool inUse;
public:
	MotorM6C1() : MotorM6C{0} {inUse = true;}
	static ClassIdentifier info;
	const ClassIdentifier getInfo(){return info;}
	~MotorM6C1(){inUse = false;}
	static bool isCreatable(){return !inUse;}

};

/**
 * Instance 2
 */
class MotorM6C2 : public MotorM6C{
private:
	static bool inUse;
public:
	MotorM6C2() : MotorM6C{1} {inUse = true;}
	static ClassIdentifier info;
	const ClassIdentifier getInfo(){return info;}
	~MotorM6C2(){inUse = false;}
	static bool isCreatable(){return !inUse;}

};
#endif
#endif /* USEREXTENSIONS_SRC_MOTOR_M6C_H_ */
