#include "pch.h"
#include "logic_outputs.h"
#include "can_channel_reader.h"
#include "shutdown_controller.h"

float LogicOutputs::getChannelValue(can_channel_e channel) {
    auto result = readCanOutputChannel(channel);
    
    if (result.Valid) {
        return result.Value;
    }
    
    // Return 0 if sensor is invalid/unavailable
    // This will cause conditions to evaluate false for invalid sensors
    return 0.0f;
}

bool LogicOutputs::evaluateCondition(const LogicOutputCondition& cond, bool prevState) {
    auto leftResult = readCanOutputChannel(cond.var);
    
    if (!leftResult.Valid) {
        return false;
    }
    
    float leftValue = leftResult.Value;
    float rightValue;
    
    if (cond.op >= CMP_Equal_Var) {
        auto rightResult = readCanOutputChannel(cond.compareVar);
        
        if (!rightResult.Valid) {
            return false;
        }
        
        rightValue = rightResult.Value;
    } else {
        rightValue = cond.compareValue;
    }
    
    float threshold = rightValue;
    
    if (cond.hysteresis > 0 && prevState) {
        switch (cond.op) {
            case CMP_GreaterThan_Value:
            case CMP_GreaterThan_Var:
            case CMP_GreaterOrEqual_Value:
            case CMP_GreaterOrEqual_Var:
                threshold = rightValue - cond.hysteresis;
                break;
                
            case CMP_LessThan_Value:
            case CMP_LessThan_Var:
            case CMP_LessOrEqual_Value:
            case CMP_LessOrEqual_Var:
                threshold = rightValue + cond.hysteresis;
                break;
                
            default:
                break;
        }
    }
    
    switch (cond.op) {
        case CMP_Equal_Value:
        case CMP_Equal_Var:
            return absF(leftValue - rightValue) < 0.01f;
            
        case CMP_NotEqual_Value:
        case CMP_NotEqual_Var:
            return absF(leftValue - rightValue) >= 0.01f;
            
        case CMP_GreaterThan_Value:
        case CMP_GreaterThan_Var:
            return leftValue > threshold;
            
        case CMP_LessThan_Value:
        case CMP_LessThan_Var:
            return leftValue < threshold;
            
        case CMP_GreaterOrEqual_Value:
        case CMP_GreaterOrEqual_Var:
            return leftValue >= threshold;
            
        case CMP_LessOrEqual_Value:
        case CMP_LessOrEqual_Var:
            return leftValue <= threshold;
            
        default:
            return false;
    }
}

bool LogicOutputs::evaluateLogic(logic_output_logic_e logic, bool cond[5]) {
    switch (logic) {
        case LOGIC_1:
            return cond[0];
            
        case LOGIC_1or2:
            return cond[0] || cond[1];
            
        case LOGIC_1and2:
            return cond[0] && cond[1];
            
        case LOGIC_1set_2reset:
            // SR latch handled separately - should not reach here
            return false;
            
        case LOGIC_1or2or3:
            return cond[0] || cond[1] || cond[2];
            
        case LOGIC_1and2or3:
            return (cond[0] && cond[1]) || cond[2];
            
        case LOGIC_1or2_and3:
            return (cond[0] || cond[1]) && cond[2];
            
        case LOGIC_1and2and3:
            return cond[0] && cond[1] && cond[2];
            
        case LOGIC_1or2or3or4:
            return cond[0] || cond[1] || cond[2] || cond[3];
            
        case LOGIC_1and2or3or4:
            return (cond[0] && cond[1]) || cond[2] || cond[3];
            
        case LOGIC_1and2and3and4:
            return cond[0] && cond[1] && cond[2] && cond[3];
            
        case LOGIC_1or2_and3and4:
            return (cond[0] || cond[1]) && cond[2] && cond[3];
            
        case LOGIC_1or2or3_and4:
            return (cond[0] || cond[1] || cond[2]) && cond[3];
            
        case LOGIC_1or2or3or4or5:
            return cond[0] || cond[1] || cond[2] || cond[3] || cond[4];
            
        case LOGIC_1and2and3and4and5:
            return cond[0] && cond[1] && cond[2] && cond[3] && cond[4];
            
        case LOGIC_1or2or3or4_and5:
            return (cond[0] || cond[1] || cond[2] || cond[3]) && cond[4];
            
        default:
            return false;
    }
}

void LogicOutputs::updateOutput(int index) {
    auto& outputConfig = engineConfiguration->logicOutputs[index];
    auto& state = states[index];
    
    if (!outputConfig.enable) {
        state.outputActive = false;
        state.conditionResult = false;
        state.srLatch = false;
        // De-init pin when disabled
        if (isBrainPinValid(outputConfig.controlPin)) {
            outputPins[index].deInit();
        }
        return;
    }
    
    // Initialize pin if needed
    if (isBrainPinValid(outputConfig.controlPin)) {
        if (!outputPins[index].isInitialized()) {
            char pinName[32];
            snprintf(pinName, sizeof(pinName), "Logic output %d", index + 1);
            outputPins[index].initPin(pinName, outputConfig.controlPin);
        }
    }
    
    // Evaluate all conditions with hysteresis
    bool conditions[5];
    
    // Condition 1
    conditions[0] = evaluateCondition(outputConfig.conditions[0], state.prevCondition1);
    state.prevCondition1 = conditions[0];
    
    // Condition 2
    conditions[1] = evaluateCondition(outputConfig.conditions[1], state.prevCondition2);
    state.prevCondition2 = conditions[1];
    
    // Condition 3
    conditions[2] = evaluateCondition(outputConfig.conditions[2], state.prevCondition3);
    state.prevCondition3 = conditions[2];
    
    // Condition 4
    conditions[3] = evaluateCondition(outputConfig.conditions[3], state.prevCondition4);
    state.prevCondition4 = conditions[3];
    
    // Condition 5
    conditions[4] = evaluateCondition(outputConfig.conditions[4], state.prevCondition5);
    state.prevCondition5 = conditions[4];
    
    // Combine conditions based on logic mode
    bool result;
    if (outputConfig.conditionsLogic == LOGIC_1set_2reset) {
        // SR Latch: condition 1 sets, condition 2 resets
        if (conditions[0]) {
            state.srLatch = true;
        }
        if (conditions[1]) {
            state.srLatch = false;
        }
        result = state.srLatch;
    } else {
        result = evaluateLogic(outputConfig.conditionsLogic, conditions);
    }
    
    state.conditionResult = result;
    
    // Apply inversion if configured
    if (outputConfig.inverted) {
        result = !result;
    }
    
    // Handle turn on/off delays
    efitimems_t nowMs = getTimeNowMs();
    uint16_t nowMs16 = (uint16_t)(nowMs & 0xFFFF);  // Use lower 16 bits for timer
    
    if (result && !state.outputActive) {
        // Conditions met, want to turn ON
        if (state.turnOnTimer == 0) {
            state.turnOnTimer = nowMs16;
        }
        
        // Wrap-safe comparison using uint16_t arithmetic
        uint16_t elapsed = (uint16_t)(nowMs16 - state.turnOnTimer);
        if (elapsed >= outputConfig.turnOnDelayMs) {
            state.outputActive = true;
            state.turnOnTimer = 0;
            state.turnOffTimer = 0;
        }
    } else if (!result && state.outputActive) {
        // Conditions not met, want to turn OFF
        if (state.turnOffTimer == 0) {
            state.turnOffTimer = nowMs16;
        }
        
        // Wrap-safe comparison using uint16_t arithmetic
        uint16_t elapsed = (uint16_t)(nowMs16 - state.turnOffTimer);
        if (elapsed >= outputConfig.turnOffDelayMs) {
            state.outputActive = false;
            state.turnOffTimer = 0;
            state.turnOnTimer = 0;
        }
    } else {
        // Reset timers if state matches desired state
        state.turnOnTimer = 0;
        state.turnOffTimer = 0;
    }
    
    // Set physical output pin with optional flashing
    if (isBrainPinValid(outputConfig.controlPin)) {
        bool pinState = state.outputActive;
        
        // Apply flash mode to physical pin only
        if (state.outputActive && outputConfig.flashMode != FLASH_Off) {
            efitimems_t now = getTimeNowMs();
            uint16_t period;
            
            switch (outputConfig.flashMode) {
                case FLASH_Slow:
                    period = 1000;  // 1 Hz
                    break;
                case FLASH_Fast:
                    period = 200;   // 5 Hz
                    break;
                case FLASH_VeryFast:
                    period = 100;   // 10 Hz
                    break;
                default:
                    period = 1000;
                    break;
            }
            
            // 50% duty cycle square wave
            pinState = (now % period) < (period / 2);
        }
        
        outputPins[index].setValue(pinState);
    }
    
    // Execute action based on output state
    // Note: flags are reset at the start of update(), so we only set them if active
    // This allows multiple outputs to OR together (any active output will cut)
    if (state.outputActive) {
        switch (outputConfig.outputFunction) {
            case ACTION_TurnOffEngine:
                doScheduleStopEngine(StopRequestedReason::LogicOutput);
                break;
                
            case ACTION_CutFuel:
                engine->engineState.logicOutputFuelCut = true;
                break;
                
            case ACTION_CutIgnition:
                engine->engineState.logicOutputIgnCut = true;
                break;
                
            case ACTION_CutFuelAndSpark:
                engine->engineState.logicOutputFuelCut = true;
                engine->engineState.logicOutputIgnCut = true;
                break;
                
            case ACTION_LimitRpm:
                engine->engineState.logicOutputRpmLimit = true;
                break;
                
            case ACTION_None:
            default:
                // Do nothing, just control the pin
                break;
        }
    }
}

void LogicOutputs::update() {
    // Reset all action flags before evaluating outputs
    // This ensures proper restore when all outputs become inactive
    engine->engineState.logicOutputFuelCut = false;
    engine->engineState.logicOutputIgnCut = false;
    engine->engineState.logicOutputRpmLimit = false;
    
    for (int i = 0; i < 10; i++) {
        updateOutput(i);
        // Update outputChannels for CAN/TS access
        engine->outputChannels.logicOutput[i] = states[i].outputActive;
    }
}

bool LogicOutputs::isOutputActive(int index) const {
    if (index < 0 || index >= 10) {
        return false;
    }
    return states[index].outputActive;
}

// Global instance
static LogicOutputs logicOutputs;

void updateLogicOutputs() {
    logicOutputs.update();
}

bool isLogicOutputActive(int index) {
    return logicOutputs.isOutputActive(index);
}