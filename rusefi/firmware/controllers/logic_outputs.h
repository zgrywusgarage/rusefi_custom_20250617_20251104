#pragma once
#include "engine_configuration.h"
#include "efi_gpio.h"

class LogicOutputs {
public:
    void update();
    bool isOutputActive(int index) const;
    
private:
    struct LogicOutputState {
        uint16_t turnOnTimer = 0;     // milliseconds, max 65535ms = 65 seconds
        uint16_t turnOffTimer = 0;    // milliseconds, max 65535ms = 65 seconds
        
        // Packed bools to save RAM
        uint8_t conditionResult : 1;
        uint8_t outputActive : 1;
        uint8_t srLatch : 1;
        uint8_t prevCondition1 : 1;
        uint8_t prevCondition2 : 1;
        uint8_t prevCondition3 : 1;
        uint8_t prevCondition4 : 1;
        uint8_t prevCondition5 : 1;
        
        LogicOutputState() 
            : conditionResult(0), outputActive(0), srLatch(0)
            , prevCondition1(0), prevCondition2(0), prevCondition3(0)
            , prevCondition4(0), prevCondition5(0) {}
    };
    
    LogicOutputState states[10];
    OutputPin outputPins[10];
    
    float getChannelValue(can_channel_e channel);
    bool evaluateCondition(const LogicOutputCondition& cond, bool prevState);
    bool evaluateLogic(logic_output_logic_e logic, bool cond[5]);
    void updateOutput(int index);
};

void updateLogicOutputs();
bool isLogicOutputActive(int index);