#if !defined(BBRUNLOOP_H)
#define BBRUNLOOP_H

#include "BBSubsystem.h"

#include <vector>
#include <functional>

namespace bb {

class Runloop: public Subsystem {
public:
	static Runloop runloop;

	static const uint64_t DEFAULT_CYCLETIME = 10000;

	virtual Result start(ConsoleStream* stream = NULL);
	virtual Result stop(ConsoleStream* stream = NULL);
	virtual Result step();

	virtual Result handleConsoleCommand(const std::vector<String>& words, ConsoleStream *stream);

	unsigned long getSequenceNumber() { return seqnum_; }
	virtual unsigned long sequenceNumber(bool autoincrement = false) { return seqnum_; }


	void setCycleTimeMicros(unsigned long microseconds); // not milli, micro.
	unsigned long cycleTimeMicros();
	float cycleTimeSeconds() { return ((float)cycleTimeMicros())/1e6f; }

	// Make clear that the current cycle will likely overrun the time budget, and suppress message.
	// Only valid for the current cycle, flag will be cleared after using.
	void excuseOverrun();

	uint64_t millisSinceStart();

	//! Timing over the last complete window of TIMING_WINDOW_US, in microseconds. All 0 until the first one is over.
	struct TimingStats {
		unsigned long count = 0;             // cycles in the window
		float mean = 0, stddev = 0;
		unsigned long min = 0, max = 0;
	};
	static const unsigned long TIMING_WINDOW_US = 1000000;

	//! The whole cycle's work, without the wait until the next one
	TimingStats cycleTiming() const { return cycleTiming_.stats(); }
	//! The step() of one subsystem, in the order of SubsystemManager::subsystems()
	TimingStats subsystemTiming(size_t index) const { return index < subsystemTiming_.size() ? subsystemTiming_[index].stats() : TimingStats(); }
	//! Cycles over cycleTimeMicros() in the last window; excused ones (excuseOverrun()) are counted separately
	unsigned long overruns() const { return overruns_; }
	unsigned long excusedOverruns() const { return excusedOverruns_; }
	void printTiming(ConsoleStream* stream);


	// Schedule a timed callback (oneshot or recurring). Please note that this is currently only working within
	// the runloop granularity. E.g. if you're running a runloop with a cycle time of 10,000us or 10ms, timed
	// callback execution will have a granularity of 10ms. Do not use for high precision events obviously... :-)
	virtual void* scheduleTimedCallback(uint64_t milliseconds, std::function<void(void)> cb, bool oneshot = true);
	virtual Result cancelTimedCallback(void* handle);

	enum StreamCallbackType {
		STREAM_READ = 0x1,
		STREAM_WRITE = 0x2
	};

	virtual void* addStreamCallback(Stream* s, StreamCallbackType t, std::function<void(Stream*)> cb);
	virtual Result cancelStreamCallback(void* handle);

protected:
	void runStreams();

	//! Sums over the running window, and those of the last complete one. Fixed size, nothing is allocated per cycle.
	class TimingSection {
	public:
		void add(unsigned long us);
		void closeWindow() { done_ = running_; running_ = Sums(); }
		unsigned long last() const { return last_; }
		TimingStats stats() const;
	protected:
		struct Sums {
			uint64_t sumSq = 0;
			uint32_t sum = 0, count = 0, min = 0, max = 0;
		} running_, done_;
		uint32_t last_ = 0;
	};
	void updateTiming(unsigned long looptime);

	TimingSection cycleTiming_;
	std::vector<TimingSection> subsystemTiming_;
	unsigned long windowStart_ = 0;
	unsigned long overruns_ = 0, excusedOverruns_ = 0;               // last complete window
	unsigned long overrunsRunning_ = 0, excusedOverrunsRunning_ = 0;

	struct TimedCallback {
		uint64_t triggerMS, deltaMS;
		bool oneshot;
		std::function<void()> cb;
	};

	std::vector<TimedCallback> timedCallbacks_;

	struct StreamCallback {
		Stream* stream;
		StreamCallbackType type;
		std::function<void(Stream*)> cb;
	};

	std::vector<StreamCallback> streamCallbacks_;

	Runloop();
	bool running_;
	unsigned long seqnum_;
	unsigned long cycleTime_;
	unsigned long startTime_;
	bool runningStatus_, suppressOverrun_;
	bool excuseOverrun_;
};

};

#endif