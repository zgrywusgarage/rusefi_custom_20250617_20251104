#include "pch.h"
#include "throttle_model.h"
#include "gppwm_channel_reader.h"
#include "io_pins.h"
#include "bmw_mfl.h"
#include "can_bit_builder.h"
#include "math_channel.h"
#include "electronic_throttle.h"

// readCanVirtualInput() is declared in can_channel_reader.h

// Recursion depth tracking to prevent stack overflow from circular dependencies in User Tables
static thread_local int userTableRecursionDepth = 0;
constexpr int MAX_USER_TABLE_RECURSION_DEPTH = 8;

expected<float> readCanOutputChannel(can_channel_e channels) {
    switch (channels) {
        case CANCH_Zero: return 0;

        // AC
        case CANCH_AcButtonState:                     return engine->module<AcController>()->acButtonState ? 1.0f : 0.0f;
        case CANCH_AcState:                           return engine->module<AcController>()->m_acEnabled ? 1.0f : 0.0f;
        case CANCH_AcPressure:                        return Sensor::get(SensorType::AcPressure);

        // Pedal & intent
        case CANCH_AcceleratorPedal:                  return Sensor::get(SensorType::AcceleratorPedal);
        case CANCH_AcceleratorPedalPrimary:           return Sensor::get(SensorType::AcceleratorPedalPrimary);
        case CANCH_AcceleratorPedalSecondary:         return Sensor::get(SensorType::AcceleratorPedalSecondary);
        case CANCH_DriverThrottleIntent:              return Sensor::get(SensorType::DriverThrottleIntent);

        // Environment & baro
        case CANCH_AmbientTemperature:                return Sensor::get(SensorType::AmbientTemperature);
        case CANCH_AntilagTriggered:                  return engine->outputChannels.antilagTriggered ? 1.0f : 0.0f;
        case CANCH_BaroPressure:                      return Sensor::get(SensorType::BarometricPressure);

        // Aux analogs & speeds & temps
        case CANCH_AuxAnalog1:                        return Sensor::get(SensorType::AuxAnalog1);
        case CANCH_AuxAnalog2:                        return Sensor::get(SensorType::AuxAnalog2);
        case CANCH_AuxAnalog3:                        return Sensor::get(SensorType::AuxAnalog3);
        case CANCH_AuxAnalog4:                        return Sensor::get(SensorType::AuxAnalog4);
        case CANCH_AuxAnalog5:                        return Sensor::get(SensorType::AuxAnalog5);
        case CANCH_AuxAnalog6:                        return Sensor::get(SensorType::AuxAnalog6);
        case CANCH_AuxAnalog7:                        return Sensor::get(SensorType::AuxAnalog7);
        case CANCH_AuxAnalog8:                        return Sensor::get(SensorType::AuxAnalog8);
        case CANCH_AuxLinear1:                        return Sensor::get(SensorType::AuxLinear1);
        case CANCH_AuxLinear2:                        return Sensor::get(SensorType::AuxLinear2);
        case CANCH_AuxLinear3:                        return Sensor::get(SensorType::AuxLinear3);
        case CANCH_AuxLinear4:                        return Sensor::get(SensorType::AuxLinear4);
        case CANCH_AuxSpeed1:                         return engine->outputChannels.auxSpeed1;
        case CANCH_AuxSpeed2:                         return engine->outputChannels.auxSpeed2;
        case CANCH_AuxTemp1:                          return Sensor::get(SensorType::AuxTemp1);
        case CANCH_AuxTemp2:                          return Sensor::get(SensorType::AuxTemp2);

        // Switches
        case CANCH_CanSwitch1:                        return expected<float>{ readCanVirtualInput(0) ? 1.0f : 0.0f };
        case CANCH_CanSwitch2:                        return expected<float>{ readCanVirtualInput(1) ? 1.0f : 0.0f };
        case CANCH_CanSwitch3:                        return expected<float>{ readCanVirtualInput(2) ? 1.0f : 0.0f };
        case CANCH_CanSwitch4:                        return expected<float>{ readCanVirtualInput(3) ? 1.0f : 0.0f };
        case CANCH_CanSwitch5:                        return expected<float>{ readCanVirtualInput(4) ? 1.0f : 0.0f };
        case CANCH_CanSwitch6:                        return expected<float>{ readCanVirtualInput(5) ? 1.0f : 0.0f };
        case CANCH_CanSwitch7:                        return expected<float>{ readCanVirtualInput(6) ? 1.0f : 0.0f };
        case CANCH_CanSwitch8:                        return expected<float>{ readCanVirtualInput(7) ? 1.0f : 0.0f };

        // Bit Builders
        case CANCH_BitBuilder1:                        return readBitBuilderChannel(0);
        case CANCH_BitBuilder2:                        return readBitBuilderChannel(1);
        case CANCH_BitBuilder3:                        return readBitBuilderChannel(2);
        case CANCH_BitBuilder4:                        return readBitBuilderChannel(3);
        case CANCH_BitBuilder5:                        return readBitBuilderChannel(4);
        case CANCH_BitBuilder6:                        return readBitBuilderChannel(5);
        case CANCH_BitBuilder7:                        return readBitBuilderChannel(6);
        case CANCH_BitBuilder8:                        return readBitBuilderChannel(7);

        // States
        case CANCH_BrakePedalState:                   return engine->engineState.brakePedalState ? 1.0f : 0.0f;
        case CANCH_ClutchDownState:                   return engine->engineState.clutchDownState ? 1.0f : 0.0f;
        case CANCH_ClutchUpState:                     return engine->engineState.clutchUpState ? 1.0f : 0.0f;

        // Core sensors
		case CANCH_Rpm:                               return Sensor::get(SensorType::Rpm);
        case CANCH_Clt:                               return Sensor::get(SensorType::Clt);
        case CANCH_Iat:                               return Sensor::get(SensorType::Iat);
        case CANCH_Map:                               return Sensor::get(SensorType::Map);
        case CANCH_Map2:                              return Sensor::get(SensorType::Map2);
        case CANCH_Maf:                               return Sensor::get(SensorType::Maf);
        case CANCH_Maf2:                              return Sensor::get(SensorType::Maf2);
		case CANCH_Tps1:                              return Sensor::get(SensorType::Tps1);
		case CANCH_Tps2:                              return Sensor::get(SensorType::Tps2);
        case CANCH_OilPressure:                       return Sensor::get(SensorType::OilPressure);
        case CANCH_OilTemp:                           return Sensor::get(SensorType::OilTemperature);
        case CANCH_BatteryVoltage:                    return Sensor::get(SensorType::BatteryVoltage);
        case CANCH_VehicleSpeed:                      return Sensor::get(SensorType::VehicleSpeed);
        case CANCH_DetectedGear:                      return Sensor::get(SensorType::DetectedGear);
        case CANCH_DfcoActive:                        return engine->outputChannels.dfcoActive ? 1.0f : 0.0f;

        // Compressor (TIP side)
        case CANCH_CompressorDischargePressure:       return Sensor::get(SensorType::CompressorDischargePressure);
        case CANCH_CompressorDischargeTemperature:    return Sensor::get(SensorType::CompressorDischargeTemperature);

        // ETB
        case CANCH_Etb1Duty:                          return (float)engine->outputChannels.etb1DutyCycle;
        case CANCH_Etb1Target:                        return engine->etbControllers[0] ? engine->etbControllers[0]->getCurrentTarget() : 0.0f;
        case CANCH_Etb2Target:                        return engine->etbControllers[1] ? engine->etbControllers[1]->getCurrentTarget() : 0.0f;

        // Boost
        case CANCH_BoostControlTarget:                return (float)engine->module<BoostController>().unmock().boostControlTarget;
        case CANCH_BoostOutput:                       return (float)engine->module<BoostController>().unmock().boostOutput;

        // Fueling
        case CANCH_FuelPressure:                      return Sensor::get(SensorType::FuelPressureInjector);
        case CANCH_FuelPressureDelta: {
            auto fuelPressure = Sensor::get(SensorType::FuelPressureInjector);
            auto map = Sensor::get(SensorType::Map);
            if (fuelPressure && map) {
                return fuelPressure.Value - map.Value;
            }
            return unexpected;
        }
        case CANCH_FuelPressureHigh:                  return Sensor::get(SensorType::FuelPressureHigh);
        case CANCH_FuelPressureLow:                   return Sensor::get(SensorType::FuelPressureLow);
        case CANCH_FuelTemperature:                   return Sensor::get(SensorType::FuelTemperature);
        case CANCH_GppwmOutput1:                      return (float)engine->outputChannels.gppwmOutput[0];
        case CANCH_GppwmOutput2:                      return (float)engine->outputChannels.gppwmOutput[1];
        case CANCH_GppwmOutput3:                      return (float)engine->outputChannels.gppwmOutput[2];
        case CANCH_GppwmOutput4:                      return (float)engine->outputChannels.gppwmOutput[3];
        case CANCH_EthanolPercent:                    return Sensor::get(SensorType::FuelEthanolPercent);
        case CANCH_FuelLevel:                         return Sensor::get(SensorType::FuelLevel);
        case CANCH_FuelLoad:                          return getFuelingLoad();
        case CANCH_FuelCutReason:                     return (float)engine->outputChannels.fuelCutReason;
        case CANCH_FuelFlowRate:                      return (float)engine->outputChannels.fuelFlowRate;
        case CANCH_InjectionPulseWidth:               return (float)engine->outputChannels.actualLastInjection;
        case CANCH_InjectionPulseWidthStage2:         return (float)engine->outputChannels.actualLastInjectionStage2;
        case CANCH_InjectorDutyCycle:                 return (float)engine->outputChannels.injectorDutyCycle;
        case CANCH_InjectorDutyCycleStage2:           return (float)engine->outputChannels.injectorDutyCycleStage2;
		
		// Logic Outputs
		case CANCH_LogicOutput1:                      return engine->outputChannels.logicOutput[0];
		case CANCH_LogicOutput2:                      return engine->outputChannels.logicOutput[1];
		case CANCH_LogicOutput3:                      return engine->outputChannels.logicOutput[2];
		case CANCH_LogicOutput4:                      return engine->outputChannels.logicOutput[3];
		case CANCH_LogicOutput5:                      return engine->outputChannels.logicOutput[4];
		case CANCH_LogicOutput6:                      return engine->outputChannels.logicOutput[5];
		case CANCH_LogicOutput7:                      return engine->outputChannels.logicOutput[6];
		case CANCH_LogicOutput8:                      return engine->outputChannels.logicOutput[7];
		case CANCH_LogicOutput9:                      return engine->outputChannels.logicOutput[8];
		case CANCH_LogicOutput10:                     return engine->outputChannels.logicOutput[9];

        // Ignition / load / knock
		case CANCH_CoilDutyCycle:                     return (float)engine->outputChannels.coilDutyCycle;
        case CANCH_IgnitionLoad:                      return getIgnitionLoad();
        case CANCH_IgnitionAdvance:                   return engine->engineState.timingAdvance[0];
        case CANCH_KnockCount:                        return engine->module<KnockController>()->m_knockCount;
        case CANCH_KnockLevel:                        return engine->module<KnockController>()->m_knockLevel;
        case CANCH_KnockThreshold:                    return engine->module<KnockController>()->m_knockThreshold;
        case CANCH_KnockCyl1:                         return engine->module<KnockController>()->m_knockCyl[0];
        case CANCH_KnockCyl2:                         return engine->module<KnockController>()->m_knockCyl[1];
        case CANCH_KnockCyl3:                         return engine->module<KnockController>()->m_knockCyl[2];
        case CANCH_KnockCyl4:                         return engine->module<KnockController>()->m_knockCyl[3];
        case CANCH_KnockCyl5:                         return engine->module<KnockController>()->m_knockCyl[4];
        case CANCH_KnockCyl6:                         return engine->module<KnockController>()->m_knockCyl[5];
        case CANCH_KnockCyl7:                         return engine->module<KnockController>()->m_knockCyl[6];
        case CANCH_KnockCyl8:                         return engine->module<KnockController>()->m_knockCyl[7];
        case CANCH_KnockCyl9:                         return engine->module<KnockController>()->m_knockCyl[8];
        case CANCH_KnockCyl10:                        return engine->module<KnockController>()->m_knockCyl[9];
        case CANCH_KnockCyl11:                        return engine->module<KnockController>()->m_knockCyl[10];
        case CANCH_KnockCyl12:                        return engine->module<KnockController>()->m_knockCyl[11];

        // Lambda / AFR
        case CANCH_Lambda1:                           return Sensor::get(SensorType::Lambda1);
        case CANCH_Lambda2:                           return Sensor::get(SensorType::Lambda2);
        case CANCH_LaunchTriggered:                   return engine->outputChannels.launchTriggered ? 1.0f : 0.0f;
        case CANCH_Afr:                               return (float)engine->outputChannels.AFRValue;
        case CANCH_Afr2:                              return (float)engine->outputChannels.AFRValue2;
        case CANCH_TargetAfr:                         return (float)engine->fuelComputer.targetLambda * STOICH_RATIO;
        case CANCH_TargetLambda:                      return (float)engine->fuelComputer.targetLambda;

        // EGT
        case CANCH_Egt1:                              return Sensor::get(SensorType::EGT1);
        case CANCH_Egt2:                              return Sensor::get(SensorType::EGT2);
        case CANCH_Egt3:                              return Sensor::get(SensorType::EGT3);
        case CANCH_Egt4:                              return Sensor::get(SensorType::EGT4);
        case CANCH_Egt5:                              return Sensor::get(SensorType::EGT5);
        case CANCH_Egt6:                              return Sensor::get(SensorType::EGT6);
        case CANCH_Egt7:                              return Sensor::get(SensorType::EGT7);
        case CANCH_Egt8:                              return Sensor::get(SensorType::EGT8);

        // Lua gauges
        case CANCH_LuaGauge1:                         return engine->outputChannels.luaGauges[0];
        case CANCH_LuaGauge2:                         return engine->outputChannels.luaGauges[1];
        case CANCH_LuaGauge3:                         return engine->outputChannels.luaGauges[2];
        case CANCH_LuaGauge4:                         return engine->outputChannels.luaGauges[3];
        case CANCH_LuaGauge5:                         return engine->outputChannels.luaGauges[4];
        case CANCH_LuaGauge6:                         return engine->outputChannels.luaGauges[5];
        case CANCH_LuaGauge7:                         return engine->outputChannels.luaGauges[6];
        case CANCH_LuaGauge8:                         return engine->outputChannels.luaGauges[7];

        // MFL (BMW)
        case CANCH_MflIo:                             return bmwMfl.isIoPressed() ? 1.0f : 0.0f;
        case CANCH_MflMinus:                          return bmwMfl.isMinusPressed() ? 1.0f : 0.0f;
        case CANCH_MflOn:                             return bmwMfl.isOnPressed() ? 1.0f : 0.0f;
        case CANCH_MflPlus:                           return bmwMfl.isPlusPressed() ? 1.0f : 0.0f;

        // Raw sensor voltages
        case CANCH_RawAcPressureV:                    return (float)engine->outputChannels.rawAcPressure;
        case CANCH_RawAfrV:                           return (float)engine->outputChannels.rawAfr;
        case CANCH_RawAmbientTempV:                   return (float)engine->outputChannels.rawAmbientTemp;
        case CANCH_RawAuxTemp1V:                      return (float)engine->outputChannels.rawAuxTemp1;
        case CANCH_RawAuxTemp2V:                      return (float)engine->outputChannels.rawAuxTemp2;
        case CANCH_RawBatteryV:                       return (float)engine->outputChannels.rawBattery;
        case CANCH_RawCltV:                           return (float)engine->outputChannels.rawClt;
        case CANCH_RawFuelLevelV:                     return (float)engine->outputChannels.rawFuelLevel;
        case CANCH_RawIatV:                           return (float)engine->outputChannels.rawIat;
        case CANCH_RawIdlePositionSensorV:            return (float)engine->outputChannels.rawIdlePositionSensor;
        case CANCH_RawMaf2V:                          return (float)engine->outputChannels.rawMaf2;
        case CANCH_RawMafV:                           return (float)engine->outputChannels.rawMaf;
        case CANCH_RawMapV:                           return (float)engine->outputChannels.rawMap;
        case CANCH_RawOilPressureV:                   return (float)engine->outputChannels.rawOilPressure;
        case CANCH_RawPpsPrimaryV:                    return (float)engine->outputChannels.rawPpsPrimary;
        case CANCH_RawPpsSecondaryV:                  return (float)engine->outputChannels.rawPpsSecondary;
        case CANCH_RawTps1PrimaryV:                   return (float)engine->outputChannels.rawTps1Primary;
        case CANCH_RawTps1SecondaryV:                 return (float)engine->outputChannels.rawTps1Secondary;
        case CANCH_RawTps2PrimaryV:                   return (float)engine->outputChannels.rawTps2Primary;
        case CANCH_RawTps2SecondaryV:                 return (float)engine->outputChannels.rawTps2Secondary;
        case CANCH_RawWastegatePositionV:             return (float)engine->outputChannels.rawWastegatePosition;

        // Engine/MCU status
        case CANCH_Seconds:                           return (float)getTimeNowMs() / 1000.0f;
        case CANCH_EngineRunTime:                     return engine->outputChannels.engineRunTime;
        case CANCH_McuTemperature:                    return engine->outputChannels.internalMcuTemperature;

        // Throttle model
        case CANCH_ThrottleInletPressure:             return Sensor::get(SensorType::ThrottleInletPressure);
        case CANCH_ThrottlePressureRatio:             return engine->outputChannels.throttlePressureRatio;
        case CANCH_ThrottleEffectiveAreaOpening:      return engine->outputChannels.throttleEffectiveAreaOpening;

        // Misc outputs
        case CANCH_IdlePosition:                      return (float)engine->outputChannels.idlePositionSensor;
        case CANCH_IdleTarget:                        return (float)engine->module<IdleController>().unmock().idleTarget;
        case CANCH_VirtualDynoTorque:                 return engine->outputChannels.torque;
        case CANCH_VirtualDynoHp:                     return engine->outputChannels.hp;
        case CANCH_VECurrent:                         return (float)engine->outputChannels.veValue;
        case CANCH_TotalSparkCut:                     return engine->outputChannels.totalSparkCut;
        case CANCH_SparkCutReason:                    return (float)engine->outputChannels.sparkCutReason;
        case CANCH_WastegatePosition:                 return (float)engine->outputChannels.wastegatePositionSensor;
        case CANCH_TurbochargerSpeed:                 return (float)engine->outputChannels.turboSpeed;
        case CANCH_ASCReduction:                      return engine->outputChannels.ascReduction;

        // Math Channels
        case CANCH_MathChannel1:                      return computeMathChannel(0);
        case CANCH_MathChannel2:                      return computeMathChannel(1);
        case CANCH_MathChannel3:                      return computeMathChannel(2);
        case CANCH_MathChannel4:                      return computeMathChannel(3);
        case CANCH_MathChannel5:                      return computeMathChannel(4);
        case CANCH_MathChannel6:                      return computeMathChannel(5);
        case CANCH_MathChannel7:                      return computeMathChannel(6);
        case CANCH_MathChannel8:                      return computeMathChannel(7);

        // User Tables
        case CANCH_UserTable1: {
            if (userTableRecursionDepth >= MAX_USER_TABLE_RECURSION_DEPTH) {
                return unexpected;
            }
            userTableRecursionDepth++;
            auto xAxisResult = readCanOutputChannel(config->userTable1XAxis);
            auto yAxisResult = readCanOutputChannel(config->userTable1YAxis);
            if (xAxisResult.Valid && yAxisResult.Valid) {
                float result = interpolate3d(config->userTable1,
                    config->userTable1YBins, yAxisResult.Value,
                    config->userTable1XBins, xAxisResult.Value);
                userTableRecursionDepth--;
                return result;
            }
            userTableRecursionDepth--;
            return unexpected;
        }
        case CANCH_UserTable2: {
            if (userTableRecursionDepth >= MAX_USER_TABLE_RECURSION_DEPTH) {
                return unexpected;
            }
            userTableRecursionDepth++;
            auto xAxisResult = readCanOutputChannel(config->userTable2XAxis);
            auto yAxisResult = readCanOutputChannel(config->userTable2YAxis);
            if (xAxisResult.Valid && yAxisResult.Valid) {
                float result = interpolate3d(config->userTable2,
                    config->userTable2YBins, yAxisResult.Value,
                    config->userTable2XBins, xAxisResult.Value);
                userTableRecursionDepth--;
                return result;
            }
            userTableRecursionDepth--;
            return unexpected;
        }
        case CANCH_UserTable3: {
            if (userTableRecursionDepth >= MAX_USER_TABLE_RECURSION_DEPTH) {
                return unexpected;
            }
            userTableRecursionDepth++;
            auto xAxisResult = readCanOutputChannel(config->userTable3XAxis);
            auto yAxisResult = readCanOutputChannel(config->userTable3YAxis);
            if (xAxisResult.Valid && yAxisResult.Valid) {
                float result = interpolate3d(config->userTable3,
                    config->userTable3YBins, yAxisResult.Value,
                    config->userTable3XBins, xAxisResult.Value);
                userTableRecursionDepth--;
                return result;
            }
            userTableRecursionDepth--;
            return unexpected;
        }
        case CANCH_UserTable4: {
            if (userTableRecursionDepth >= MAX_USER_TABLE_RECURSION_DEPTH) {
                return unexpected;
            }
            userTableRecursionDepth++;
            auto xAxisResult = readCanOutputChannel(config->userTable4XAxis);
            auto yAxisResult = readCanOutputChannel(config->userTable4YAxis);
            if (xAxisResult.Valid && yAxisResult.Valid) {
                float result = interpolate3d(config->userTable4,
                    config->userTable4YBins, yAxisResult.Value,
                    config->userTable4XBins, xAxisResult.Value);
                userTableRecursionDepth--;
                return result;
            }
            userTableRecursionDepth--;
            return unexpected;
        }

        // Wheel speeds
        case CANCH_VehicleSpeedFrontLeft:             return engine->outputChannels.vehicleSpeedFrontLeft;
        case CANCH_VehicleSpeedFrontRight:            return engine->outputChannels.vehicleSpeedFrontRight;
        case CANCH_VehicleSpeedRearLeft:              return engine->outputChannels.vehicleSpeedRearLeft;
        case CANCH_VehicleSpeedRearRight:             return engine->outputChannels.vehicleSpeedRearRight;
		case CANCH_WheelSlipRatio:                    return engine->outputChannels.wheelSlipRatio;

        // VVT
        case CANCH_Vvt1InActual:                      return engine->triggerCentral.getVVTPosition(0, 0);
        case CANCH_Vvt1ExActual:                      return engine->triggerCentral.getVVTPosition(0, 1);
        case CANCH_Vvt2InActual:                      return engine->triggerCentral.getVVTPosition(1, 0);
        case CANCH_Vvt2ExActual:                      return engine->triggerCentral.getVVTPosition(1, 1);
        case CANCH_Vvt1InTarget:                      return engine->outputChannels.vvtTargets[0];
        case CANCH_Vvt1ExTarget:                      return engine->outputChannels.vvtTargets[1];
        case CANCH_Vvt2InTarget:                      return engine->outputChannels.vvtTargets[2];
        case CANCH_Vvt2ExTarget:                      return engine->outputChannels.vvtTargets[3];

        default:
            return unexpected;
    }
}