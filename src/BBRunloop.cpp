#include <Arduino.h>
#include <limits.h>
#include <LibBB.h>
#include "BBRunloop.h"
#include "BBConsole.h"
#include "BBHeapTrace.h"

bb::Runloop bb::Runloop::runloop;

bb::Runloop::Runloop() {
	name_ = "runloop";
	description_ = "Main runloop";
	help_ = "Started once after all subsystems are added. Its start() only returns if stop() is called.\n"\
"Commands:\n"\
"\ttiming:                     Timing over the last second: mean, standard deviation, min, max\n"\
"\trunning_status [on|off]:    Print running status on timing\n"\
"\tsuppress_overrun [on|off]:  Suppress overrun messages";
	cycleTime_ = DEFAULT_CYCLETIME;
	runningStatus_ = false;
	suppressOverrun_ = false;
	excuseOverrun_ = false;
}

bb::Result bb::Runloop::start(ConsoleStream* stream) {
	(void)stream;
	running_ = true;
	started_ = true;
	operationStatus_ = RES_OK;
	seqnum_ = 0;
	startTime_ = millis();
	windowStart_ = micros();

	while(running_) {
		unsigned long micros_start_loop = micros();
		seqnum_++;

		// First of all run any timed callbacks...
		uint64_t m = millis();
		for(std::vector<TimedCallback>::iterator iter = timedCallbacks_.begin(); iter != timedCallbacks_.end(); iter++) {
			if(iter->triggerMS < m) { // FIXME there is highly likely an integer wrap in here...?
				iter->cb();
				if(true == iter->oneshot) {
					iter = timedCallbacks_.erase(iter);
					if(iter == timedCallbacks_.end()) break;
				} else {
					iter->triggerMS = m + iter->deltaMS;
				}
			}
		}

#if BB_HEAP_TRACE
		bb::heapCheck("timed callbacks");
#endif
		// ...then run step() on all subsystems...
		const std::vector<Subsystem*>& subsys = SubsystemManager::manager.subsystems();
		if(subsystemTiming_.size() != subsys.size()) subsystemTiming_.resize(subsys.size());
		for(size_t i=0; i<subsystemTiming_.size(); i++) {
			Subsystem* s = subsys[i];
			unsigned long us = micros();
			if(s->isStarted() && s->operationStatus() == RES_OK) {
				s->step();
			} else {
				s->stepIfNotStarted();
			}
			subsystemTiming_[i].add(micros()-us);
#if BB_HEAP_TRACE
			bb::heapCheck(s->name());
#endif
			if(runningStatus_) Console::console.printfBroadcast("%s: %luus ", s->name(), subsystemTiming_[i].last());
		}

		// ...and run streams once...
		runStreams();
#if BB_HEAP_TRACE
		bb::heapCheck("streams");
#endif

		// ...find out how long we took...
		unsigned long micros_end_loop = micros();
		unsigned long looptime;
		if(micros_end_loop >= micros_start_loop) {
			looptime = micros_end_loop - micros_start_loop;
		} else {
			looptime = ULONG_MAX - micros_start_loop + micros_end_loop;
		}
		if(runningStatus_) Console::console.printfBroadcast("Total: %luus\n", looptime);
		updateTiming(looptime);

		// ...not overran? Then fill everything with stream callbacks and busy loop.
		if(looptime <= cycleTime_) {
			// Measured from the start of the cycle. Adding up the single rounds missed the time between them: D-O ran at
			// 94 cycles per second instead of 104.
			while(micros() - micros_start_loop < cycleTime_) {
				delayMicroseconds(1);
				runStreams();
			}
		} else if(excuseOverrun_ == false && suppressOverrun_ == false) {
			// overran? Bicker.
			// in a fixed buffer: building it with String took ~20 allocations per overrun, and on D-O (heap and stack
			// 755 bytes apart with Wi-Fi) the churn crashed malloc
			char buf[200];
			size_t n = snprintf(buf, sizeof(buf), "%ld/%ldus spent in loop: ", looptime, cycleTime_);
			for(size_t i=0; i<subsystemTiming_.size() && i<subsys.size() && n < sizeof(buf); i++) {
				n += snprintf(buf + n, sizeof(buf) - n, "%s: %luus  ", subsys[i]->name(), subsystemTiming_[i].last());
			}
			LOG(LOG_WARN, "%s\n", buf);
		}

		excuseOverrun_ = false;
	}

	started_ = false;
	operationStatus_ = RES_SUBSYS_NOT_STARTED;
	return RES_OK;
}

void bb::Runloop::TimingSection::add(unsigned long us) {
	last_ = us;
	if(running_.count == 0 || us < running_.min) running_.min = us;
	if(us > running_.max) running_.max = us;
	running_.sum += us;
	running_.sumSq += (uint64_t)us * us;
	running_.count++;
}

bb::Runloop::TimingStats bb::Runloop::TimingSection::stats() const {
	TimingStats s;
	if(done_.count == 0) return s;
	s.count = done_.count;
	s.min = done_.min;
	s.max = done_.max;
	// Variance exactly in integers (count^2 * var = count * sumSq - sum^2), so that "mean of the squares minus the
	// square of the mean" doesn't lose its digits in float. Fits: count ~100-1000 per second, sumSq < 2^50.
	uint64_t n = done_.count;
	uint64_t num = n * done_.sumSq - (uint64_t)done_.sum * done_.sum;
	// uint64_t to float by halves: the library's conversion goes through double
	float numF = float(uint32_t(num >> 32)) * 4294967296.0f + float(uint32_t(num));
	s.mean = float(done_.sum) / float(n);
	s.stddev = sqrtf(numF) / float(n);
	return s;
}

void bb::Runloop::updateTiming(unsigned long looptime) {
	cycleTiming_.add(looptime);
	if(looptime > cycleTime_) {
		if(excuseOverrun_) excusedOverrunsRunning_++;
		else overrunsRunning_++;
	}

	unsigned long now = micros();
	if(now - windowStart_ < TIMING_WINDOW_US) return;
	windowStart_ = now;
	cycleTiming_.closeWindow();
	for(auto& t: subsystemTiming_) t.closeWindow();
	overruns_ = overrunsRunning_;
	excusedOverruns_ = excusedOverrunsRunning_;
	overrunsRunning_ = excusedOverrunsRunning_ = 0;
}

void bb::Runloop::printTiming(ConsoleStream* stream) {
	if(stream == NULL) return;
	TimingStats t = cycleTiming();
	if(t.count == 0) { stream->printf("No timing yet, the first second isn't over\n"); return; }
	stream->printf("Last second, %lu cycles, in us:\n", t.count);
	stream->printf("%-12s %7s %7s %7s %7s\n", "", "mean", "stddev", "min", "max");
	const std::vector<Subsystem*>& subsys = SubsystemManager::manager.subsystems();
	for(size_t i=0; i<subsystemTiming_.size() && i<subsys.size(); i++) {
		TimingStats s = subsystemTiming(i);
		stream->printf("%-12s %7.0f %7.0f %7lu %7lu\n", subsys[i]->name(), s.mean, s.stddev, s.min, s.max);
	}
	stream->printf("%-12s %7.0f %7.0f %7lu %7lu\n", "cycle", t.mean, t.stddev, t.min, t.max);
	stream->printf("Budget %lu us, overruns %lu, excused %lu\n", cycleTime_, overruns_, excusedOverruns_);
}

void bb::Runloop::runStreams() {
	size_t ran = 0;
	for(auto& c: streamCallbacks_) {
		if(c.type & STREAM_READ && c.stream->available()) { c.cb(c.stream); ran++; }
		if(c.type & STREAM_WRITE && c.stream->availableForWrite()) { c.cb(c.stream); ran++; }
	}
	//if(ran>0) bb::printf("Ran %d streams\n", ran);
}

bb::Result bb::Runloop::stop(ConsoleStream *stream) {
	stream = stream; // make compiler happy
	if(!started_) return RES_SUBSYS_NOT_STARTED;
	return RES_SUBSYS_NOT_STOPPABLE;
}

bb::Result bb::Runloop::step() {
	return RES_OK;
}

bb::Result bb::Runloop::handleConsoleCommand(const std::vector<String>& words, ConsoleStream *stream) {
	if(words.size() == 0) return RES_CMD_UNKNOWN_COMMAND;
	if(words[0] == "timing") {
		if(words.size() != 1) return RES_CMD_INVALID_ARGUMENT_COUNT;
		printTiming(stream);
		return RES_OK;
	}
	if(words[0] == "running_status") {
		if(words.size() != 2) return RES_CMD_INVALID_ARGUMENT_COUNT;
		runningStatus_ = words[1] == "on" ? true : false;
		return RES_OK;
	}
	if(words[0] == "suppress_overrun") {
		if(words.size() != 2) return RES_CMD_INVALID_ARGUMENT_COUNT;
		suppressOverrun_ = words[1] == "on" ? true : false;
		return RES_OK;
	}

	return bb::Subsystem::handleConsoleCommand(words, stream);;
}

void bb::Runloop::setCycleTimeMicros(unsigned long t) {
 	cycleTime_ = t;
}

unsigned long bb::Runloop::cycleTimeMicros() {
	return cycleTime_;
}

void bb::Runloop::excuseOverrun() {
	excuseOverrun_ = true;
}

uint64_t bb::Runloop::millisSinceStart() {
	return millis() - startTime_;
}

void* bb::Runloop::scheduleTimedCallback(uint64_t ms, std::function<void(void)> cb, bool oneshot) {
	TimedCallback c = {millis() + ms, ms, oneshot, cb};
	timedCallbacks_.push_back(c);
	return &timedCallbacks_.back();
}

bb::Result bb::Runloop::cancelTimedCallback(void* handle) {
	for(std::vector<TimedCallback>::iterator iter = timedCallbacks_.begin(); iter != timedCallbacks_.end(); iter++) {
		if(handle == (void*)&(*iter)) {
			iter = timedCallbacks_.erase(iter);
			return RES_OK;
		}
	}
	Console::console.printfBroadcast("Callback not found!\n");
	return RES_COMMON_NOT_IN_LIST;
}

void* bb::Runloop::addStreamCallback(Stream* s, StreamCallbackType type, std::function<void(Stream*)> cb) {
	StreamCallback c = {s, type, cb};
	streamCallbacks_.push_back(c);
	return &streamCallbacks_.back();
}

bb::Result bb::Runloop::cancelStreamCallback(void* handle) {
	for(std::vector<StreamCallback>::iterator iter = streamCallbacks_.begin(); iter != streamCallbacks_.end(); iter++) {
		if(handle == (void*)&(*iter)) {
			iter = streamCallbacks_.erase(iter);
			return RES_OK;
		}
	}
	Console::console.printfBroadcast("Callback not found!\n");
	return RES_COMMON_NOT_IN_LIST;
}
