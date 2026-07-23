/**
 * @file pid.cpp
 *
 * https://en.wikipedia.org/wiki/Feedback
 * http://en.wikipedia.org/wiki/PID_controller
 *
 * @date Sep 16, 2014
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#include "pch.h"

#include "efi_pid.h"
#include "math.h"

Pid::Pid() {
	initPidClass(nullptr);
}

Pid::Pid(pid_s *p_parameters) {
	initPidClass(p_parameters);
}

void Pid::initPidClass(pid_s *p_parameters) {
	parameters = p_parameters;
	resetCounter = 0;

	Pid::reset();
}

bool Pid::isSame(const pid_s *p_parameters) const {
	if (!parameters) {
		// this 'null' could happen on first execution during initialization
		return false;
	}
	efiAssert(ObdCode::OBD_PCM_Processor_Fault, p_parameters != NULL, "PID::isSame NULL", false);
	return parameters->pFactor == p_parameters->pFactor
			&& parameters->iFactor == p_parameters->iFactor
			&& parameters->dFactor == p_parameters->dFactor
			&& parameters->offset == p_parameters->offset
			&& parameters->periodMs == p_parameters->periodMs;
}

/**
 * @param Controller input / process output
 * @returns Output from the PID controller / the input to the process
 */
float Pid::getOutput(float p_target, float p_input) {
	float dTime = MS2SEC(GET_PERIOD_LIMITED(parameters));
	return getOutput(p_target, p_input, dTime);
}

void Pid::setRuntimeGains(float p, float i, float d) {
	// Broad sanity guards (optional)
	if (!(p >= 0 && p < 1e6f)) p = 0;
	if (!(i >= 0 && i < 1e6f)) i = 0;
	if (!(d >= 0 && d < 1e6f)) d = 0;
	pOverride = p;
	iOverride = i;
	dOverride = d;
	hasRuntimeOverride = true;
}

void Pid::clearRuntimeGains() {
	hasRuntimeOverride = false;
}

float Pid::getUnclampedOutput(float p_target, float p_input, float dTime) {
	target = p_target;
	input = p_input;
	const float error = (target - input) * errorAmplificationCoef;

	const float pF = effectiveP();
	const float iF = effectiveI();
	const float dF = effectiveD();

	const float pTerm = pF * error;

	// guard first
	if (dTime <= 0.0f) {
		warning(ObdCode::CUSTOM_PID_DTERM, "PID: unexpected dTime");
		previousError = error;
		// still integrate zero to keep continuity
		return pTerm + iTerm + /* no dTerm */ 0.0f + getOffset();
	}

	updateITerm(iF * dTime * error);
	dTerm = dF / dTime * (error - previousError);
	previousError = error;

	return pTerm + iTerm + dTerm + getOffset();
}

/**
 * @param dTime seconds probably? :)
 */
float Pid::getOutput(float p_target, float p_input, float dTime) {
	float l_output = getUnclampedOutput(p_target, p_input, dTime);

	if (l_output > parameters->maxValue) {
		l_output = parameters->maxValue;
	} else if (l_output < getMinValue()) {
		l_output = getMinValue();
	}
	output = l_output;
	return output;
}

void Pid::updateFactors(float pFactor, float iFactor, float dFactor) {
	parameters->pFactor = pFactor;
	parameters->iFactor = iFactor;
	parameters->dFactor = dFactor;
	reset();
}

void Pid::reset() {
	dTerm = iTerm = 0;
	output = input = target = previousError = 0;
	errorAmplificationCoef = 1.0f;
	resetCounter++;
}

float Pid::getP() const {
	return parameters->pFactor;
}

float Pid::getI() const {
	return parameters->iFactor;
}

float Pid::getPrevError() const {
	return previousError;
}

float Pid::getIntegration() const {
	return iTerm;
}

float Pid::getD() const {
	return parameters->dFactor;
}

float Pid::getOffset(void) const {
	return parameters->offset;
}

float Pid::getMinValue(void) const {
	return parameters->minValue;
}

void Pid::setErrorAmplification(float coef) {
	errorAmplificationCoef = coef;
}

#if EFI_TUNER_STUDIO

void Pid::postState(pid_status_s& pidStatus) const {
	pidStatus.output = output;
	pidStatus.error = previousError;
	pidStatus.pTerm = parameters == nullptr ? 0 : effectiveP() * previousError;
	pidStatus.iTerm = iTerm;
	pidStatus.dTerm = dTerm;
}
#endif /* EFI_TUNER_STUDIO */

void Pid::sleep() {
#if !EFI_UNIT_TEST
	int periodMs = maxI(10, parameters->periodMs);
	chThdSleepMilliseconds(periodMs);
#endif /* EFI_UNIT_TEST */
}

void Pid::showPidStatus(const char*msg) const {
	efiPrintf("%s settings: offset=%f P=%.5f I=%.5f D=%.5f period=%dms",
			msg,
			getOffset(),
			parameters->pFactor,
			parameters->iFactor,
			parameters->dFactor,
			parameters->periodMs);

	efiPrintf("%s status: value=%.2f input=%.2f/target=%.2f iTerm=%.5f dTerm=%.5f",
			msg,
			output,
			input,
			target,
			iTerm, dTerm);

}

void Pid::updateITerm(float value) {
	iTerm += value;
	/**
	 * If we have exceeded the ability of the controlled device to hit target, the I factor will keep accumulating and approach infinity.
	 * Here we limit the I-term #353
	 */
	if (iTerm > parameters->maxValue * 100) {
		iTerm = parameters->maxValue * 100;
	}
	if (iTerm > iTermMax) {
		iTerm = iTermMax;
	}

	// this is kind of a hack. a proper fix would be having separate additional settings 'maxIValue' and 'minIValye'
	if (iTerm < -parameters->maxValue * 100)
		iTerm = -parameters->maxValue * 100;
	if (iTerm < iTermMin) {
		iTerm = iTermMin;
	}
}


PidCic::PidCic() {
	// call our derived reset()
	PidCic::reset();
}

PidCic::PidCic(pid_s *p_parameters) : Pid(p_parameters) {
	// call our derived reset()
	PidCic::reset();
}

void PidCic::reset(void) {
	Pid::reset();

	totalItermCnt = 0;
	for (int i = 0; i < PID_AVG_BUF_SIZE; i++)
		iTermBuf[i] = 0;
	iTermInvNum = 1.0f / (float)PID_AVG_BUF_SIZE;
}

float PidCic::getOutput(float p_target, float p_input, float dTime) {
	return getUnclampedOutput(p_target, p_input, dTime);
}

void PidCic::updateITerm(float value) {
	// use a variation of cascaded integrator-comb (CIC) filtering to get non-overflow iTerm
	totalItermCnt++;
	int localBufPos = (totalItermCnt >> PID_AVG_BUF_SIZE_SHIFT) % PID_AVG_BUF_SIZE;
	int localPrevBufPos = ((totalItermCnt - 1) >> PID_AVG_BUF_SIZE_SHIFT) % PID_AVG_BUF_SIZE;
	
	// reset old buffer cell
	if (localPrevBufPos != localBufPos)
		iTermBuf[localBufPos] = 0;
	// integrator stage
	iTermBuf[localBufPos] += value;
	
	// return moving average of all sums, to smoothen the result
	float iTermSum = 0;
	for (int i = 0; i < PID_AVG_BUF_SIZE; i++) {
		iTermSum += iTermBuf[i];
	}
	iTerm = iTermSum * iTermInvNum;
}

PidIndustrial::PidIndustrial() : Pid() {
}

PidIndustrial::PidIndustrial(pid_s *p_parameters) : Pid(p_parameters) {
}

float PidIndustrial::getOutput(float p_target, float p_input, float dTime) {
	float ad, bd;
	float error = (p_target - p_input) * errorAmplificationCoef;

	// Use effective (runtime or config) gains
	const float pF = effectiveP();
	const float iF = effectiveI();
	const float dF = effectiveD();

	float pTerm = pF * error;

	// Robustness for pathological scheduling
	if (dTime <= 0.0f) {
		// No derivative contribution if time step invalid
		ad = 0.0f;
		bd = 0.0f;
	} else if (fabsf(derivativeFilterLoss) > DBL_EPSILON) {
		// Filtered derivative path (legacy behavior), with pF→0 limit handled explicitly
		if (fabsf(pF) > FLT_EPSILON) {
			// Td = Kd / Kc (Standard form)
			float Td = dF / pF;
			ad = Td / (Td + dTime / derivativeFilterLoss);
			bd = pF * ad / derivativeFilterLoss;
		} else {
			// Limit pF -> 0: Td -> ∞  =>  ad -> 1, bd -> 0
			ad = 1.0f;
			bd = 0.0f;
		}
	} else {
		// Unfiltered derivative path (same as legacy else)
		ad = 0.0f;
		bd = dF / dTime;
	}

	// Derivative (backward differences with optional filtering)
	dTerm = dTerm * ad + (error - previousError) * bd;

	// Integral & anti-windup as before
	updateITerm(iF * dTime * error);

	float l_output = pTerm + iTerm + dTerm + getOffset();
	float limitedOutput = limitOutput(l_output);

	// Anti-windup feedback
	iTerm += dTime * antiwindupFreq * (limitedOutput - l_output);

	previousError = error;

	return limitedOutput;
}

float PidIndustrial::limitOutput(float v) const {
	if (v < getMinValue())
		v = getMinValue();
	if (v > parameters->maxValue)
		v = parameters->maxValue;
	return v;
}
