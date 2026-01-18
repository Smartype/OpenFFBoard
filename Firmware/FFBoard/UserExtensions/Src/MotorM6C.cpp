/*
 * MotorM6C.cpp
 *
 *  Created on: Jan 9, 2023
 *      Author: Yannick
 */

#include "target_constants.h"
#ifdef MOTOR_M6C 
#include "MotorM6C.h"
#include "CRC.h"
#include "cpp_target_config.h"
#include "array"

bool MotorM6C::crcTableInitialized = false;
std::array<uint8_t,256> MotorM6C::tableCRC8 __attribute__((section (".ccmram")));

bool MotorM6C1::inUse = false;
ClassIdentifier MotorM6C1::info = {
	 .name = "MotorM6C 1" ,
	 .id=CLSID_MOT_M6C1
};
bool MotorM6C2::inUse = false;
ClassIdentifier MotorM6C2::info = {
	 .name = "MotorM6C 2" ,
	 .id=CLSID_MOT_M6C2
};

MotorM6C::MotorM6C(uint8_t instance) : CommandHandler("m6c", CLSID_MOT_M6C1, instance),UARTDevice(motor_uart), address(address+1){
  cpr = 32767;

	//Init CRC table at runtime to save flash
	if(!crcTableInitialized){
		makeCrcTable(tableCRC8, crcpoly, 8); // Generate a CRC8 table the first time an instance is created
		crcTableInitialized = true;
	}

	// Set up uart port
	UART_InitTypeDef uartconf;
	uartconf.BaudRate = 115200;
	uartconf.WordLength = UART_WORDLENGTH_8B;
	uartconf.StopBits = UART_STOPBITS_1;
	uartconf.Parity = UART_PARITY_NONE;
	uartconf.Mode = UART_MODE_TX_RX;
	uartconf.HwFlowCtl = UART_HWCONTROL_NONE;
	uartconf.OverSampling = UART_OVERSAMPLING_8;
	uartport->reconfigurePort(uartconf);
	//writeEnablePin.reset();

	registerCommands();
	//getSettings();
}

MotorM6C::~MotorM6C() {

}


/**
 * Sends a fast cycle packet. Driver will reply with status and position
 */
void MotorM6C::sendUpdate(int16_t torque){
	// If not initialized try that instead
	if(!initialized){
		if(!getSettings()){
			return;
		}
	}
	if((HAL_GetTick()-lastSentTime>10 && waitingUpdate) || (HAL_GetTick() - lastTimeByteReceived > uartErrorTimeout && uartport->isTaken())){
//		uartport->abortReceive();
//		uarterrors++;
		uartErrorOccured = true;
		waitingUpdate = false;
//		uartport->giveSemaphore(true); // Force giving semaphore here so we don't cause a block. This may not be ideal
	}

	if(!prepareUartTransmit()){
		uartErrorOccured = true;
		return; // Could not take port
	}
  spin_buffer.target = torque;
  spin_buffer.motor_id = address;
	spin_buffer.crc = calculateCrc8(tableCRC8,(uint8_t*)&spin_buffer, sizeof(spin_buffer) - 1,crc8init);
	if(!uartport->transmit_IT((char*)(&spin_buffer), sizeof(spin_buffer))) // Send update
	{
		endUartTransfer(uartport, true); // transfer aborted
		uartport->giveSemaphore(true);
		return;
	}
	uartport->registerInterrupt(); // Wait for reply data
	lastSentTime = HAL_GetTick();
	waitingUpdate = true;
}

void MotorM6C::turn(int16_t power){
	lastTorque = power;
	sendUpdate(power);
}

Encoder* MotorM6C::getEncoder(){
	return static_cast<Encoder*>(this);
}


/**
 * In order to get a position update the fast update must be sent first by updating a torque value
 */
int32_t MotorM6C::getPos(){
	if(HAL_GetTick()-lastUpdateTime>100){
		this->turn(lastTorque); // Sending torque updates the position
	}
	return position - position_offset;
}

void MotorM6C::setPos(int32_t pos){
	position_offset = position - pos;
}

/**
 * This is requested always before position so we need to make sure we have the cpr
 */
uint32_t MotorM6C::getCpr(){
  return cpr;
}

bool MotorM6C::motorReady(){

	return initialized && !hardfault;
}

uint32_t MotorM6C::getCumstat(){
	uint32_t stat = 0;
	return stat;
}

bool MotorM6C::getSettings(){
	if(HAL_GetTick() - lastSentTime < 150){
		return false;
	}
	bool status = true;

//	if(getCumstat()){
//		pulseErrLed();
//	}

	// Clearfaults
	initialized = status;
	return status;
}

// In mV
int16_t MotorM6C::getVoltage(){
	uint32_t voltage = 20 * 1000;
	return 0;
}

// Torque in mA
int16_t MotorM6C::getTorque(){
	uint32_t torque_u = current;
  torque_u = torque_u * 8000 / 0x7fff;
	return 0;
}

void MotorM6C::restart(){
	hardfault = false;
}

void MotorM6C::updatePosition(uint16_t value){
	// Position is in raw encoder counts but overflows between 0 and 0xffff.
	value += 0x7fff; // Shift half range so we don't immediately overflow and cause a glitch
	int32_t diff = value-lastPosRep;
	if(abs(diff) > 0x7fff){
		// Overflow likely
		if(diff < 0)
			overflows += 1;
		else
			overflows -= 1;
	}
	position = value + (0xffff * overflows) - 0x7fff;
	lastPosRep = value;
	lastUpdateTime = HAL_GetTick();
}

void MotorM6C::updateCurrent(int16_t value){
  current = value;
}

void MotorM6C::updateStatus(uint8_t value){
	status = value;
	lastStatusTime = HAL_GetTick();
	hardfault = (value != 0);
	if(hardfault){
		initialized = false; // Driver has an issue
	}
}

/**
 * Checks for a failed transfer and takes the semaphore for uart port
 */
bool MotorM6C::prepareUartTransmit(){
	if(HAL_GetTick() - lastTimeByteReceived > uartErrorTimeout && uartErrorOccured){
//		uartport->abortReceive();
		resetBuffer();
	}
	return uartport->takeSemaphore(true,10);
}

/**
 * Resets the buffer and ends a transfer. must be called after every receive
 */
void MotorM6C::resetBuffer(){
	memset((char*)rxbuf,0,RXBUF_SIZE);
	rxbuf_i = 0;
	waitingUpdate = false;
	uartErrorOccured = false;
	uartport->giveSemaphore(true); // When the buffer is reset we are allowed to transmit again
}

void MotorM6C::uartRcv(char& buf){
	uint32_t errorcodes = uartport->getErrors();
	lastTimeByteReceived = HAL_GetTick();

	// Append to buffer while not overrun
	if(rxbuf_i < RXBUF_SIZE && !errorcodes){
		rxbuf[rxbuf_i++] = buf;
	}else{
		// Overrun
		uarterrors++;
		uartErrorOccured = true;
//		resetBuffer();
		/* We should actually NOT give back the semaphore immediately because data may still be sent by the device.
		 * Instead it should only be reset after a timeout...
		 */
		return;
	}
	// Check if we can parse a command
	char byte1 = rxbuf[0];

	if(waitingUpdate && byte1 == address /*motor id*/ && rxbuf_i == 10) // Fast update reply
	{
		// We know the size of the fast update
		waitingUpdate = false;

		if(calculateCrc8(tableCRC8, (uint8_t*)rxbuf, 10, crc8init) != 0){
			uartErrorOccured = true;
			crcerrors++;
			resetBuffer();
			return;
		}
		M6C_spin_reply packet;
		memcpy(&packet,(char*)rxbuf,10);
		resetBuffer(); // Done
		updatePosition(packet.angle);
		updateCurrent(packet.current);
		updateStatus(packet.faults);
		return;
	}
	else
	{
		uartport->registerInterrupt(); // Wait for next byte if nothing can be parsed yet
	}

}

void MotorM6C::startMotor(){
	if(!prepareUartTransmit()){
		uartErrorOccured = true;
		return; // Could not take port
	}

  mode_buffer.motor_id = address;
  mode_buffer.mode = 1; // current
	mode_buffer.crc = calculateCrc8(tableCRC8,(uint8_t*)&mode_buffer, sizeof(mode_buffer) - 1,crc8init);
	if(!uartport->transmit_IT((char*)(&mode_buffer), sizeof(mode_buffer))) // Send update
	{
		endUartTransfer(uartport, true); // transfer aborted
		uartport->giveSemaphore(true);
		return;
	}
	uartport->registerInterrupt(); // Wait for reply data
	lastSentTime = HAL_GetTick();
}

void MotorM6C::stopMotor(){
	turn(0);
}

EncoderType MotorM6C::getEncoderType(){
  return EncoderType::absolute;
}

void MotorM6C::startUartTransfer(UARTPort* port,bool transmit){
	// Semaphore must be taken before sending to lock temporary buffers
	if(transmit){
		//writeEnablePin.set();
	}else{
		port->takeSemaphore(transmit);
	}
}
void MotorM6C::endUartTransfer(UARTPort* port,bool transmit){
	// Disable write pin
	if(transmit){
		//writeEnablePin.reset();
	}else{
		port->giveSemaphore(transmit); // Only give semaphore for receive action. We are only allowed to transmit again after the receive buffer is processed
	}

}

void MotorM6C::registerCommands(){
	CommandHandler::registerCommands();

	registerCommand("crcerr", MotorM6C_commands::crcerrors, "CRC error count",CMDFLAG_GET);
	registerCommand("uarterr", MotorM6C_commands::uarterrors, "UART error count",CMDFLAG_GET);
	registerCommand("torque", MotorM6C_commands::torque, "Torque in mA",CMDFLAG_GET);
	registerCommand("state", MotorM6C_commands::status, "Status flags",CMDFLAG_GET);
	registerCommand("restart", MotorM6C_commands::restart, "Restart driver",CMDFLAG_GET);
}

CommandStatus MotorM6C::command(const ParsedCommand& cmd,std::vector<CommandReply>& replies){
	switch(static_cast<MotorM6C_commands>(cmd.cmdId)){
	case MotorM6C_commands::crcerrors:
		replies.emplace_back(this->crcerrors);
		break;
	case MotorM6C_commands::uarterrors:
		replies.emplace_back(this->uarterrors);
		break;
	case MotorM6C_commands::torque:
		replies.emplace_back(getTorque());
		break;
	case MotorM6C_commands::status:
		replies.emplace_back(status);
		break;
	case MotorM6C_commands::restart:
		restart();
		break;
	default:
		return CommandStatus::NOT_FOUND;
	}
	return CommandStatus::OK;

}

#endif
