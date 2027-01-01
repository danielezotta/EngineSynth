#include "AudioOut.h"

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <xaudio2.h>

#include <atomic>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

#pragma comment(lib, "xaudio2.lib")
#pragma comment(lib, "ole32.lib")

namespace es {

namespace {
// Both callbacks only raise flags and wake the worker; it does the teardown on its own thread.
struct VoiceCallback : IXAudio2VoiceCallback {
    HANDLE event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    std::atomic<bool> failed{false};
    ~VoiceCallback() { CloseHandle(event); }
    void STDMETHODCALLTYPE OnBufferEnd(void*) override { SetEvent(event); }
    void STDMETHODCALLTYPE OnVoiceProcessingPassStart(UINT32) override {}
    void STDMETHODCALLTYPE OnVoiceProcessingPassEnd() override {}
    void STDMETHODCALLTYPE OnStreamEnd() override {}
    void STDMETHODCALLTYPE OnBufferStart(void*) override {}
    void STDMETHODCALLTYPE OnLoopEnd(void*) override {}
    void STDMETHODCALLTYPE OnVoiceError(void*, HRESULT) override { failed = true; SetEvent(event); }
};
struct EngineCallback : IXAudio2EngineCallback {
    VoiceCallback* voice = nullptr;
    void STDMETHODCALLTYPE OnProcessingPassStart() override {}
    void STDMETHODCALLTYPE OnProcessingPassEnd() override {}
    // The device is gone (unplugged, default device changed): the engine is dead and has to be made again.
    void STDMETHODCALLTYPE OnCriticalError(HRESULT) override { voice->failed = true; SetEvent(voice->event); }
};

std::string Hr(const char* what, HRESULT hr)
{
    char s[96];
    sprintf_s(s, "%s (0x%08lX)", what, (unsigned long)hr);
    return s;
}
}

struct AudioOut::Impl {
    RenderFn render;
    int sampleRate = 48000, block = 240;
    std::atomic<bool> run{true}, healthy{false};
    std::thread thread;
    bool diagnostics = false;
    Timing published{};
    std::atomic<bool> timingReady{false};
    HANDLE ready = CreateEventW(nullptr, TRUE, FALSE, nullptr);   // the first open is done (either way)
    mutable std::mutex errLock;
    std::string error;

    IXAudio2* xa = nullptr;
    IXAudio2MasteringVoice* master = nullptr;
    IXAudio2SourceVoice* voice = nullptr;
    VoiceCallback cb;
    EngineCallback ecb;

    ~Impl() { CloseHandle(ready); }

    void SetError(const std::string& e) { std::lock_guard<std::mutex> g(errLock); error = e; }

    bool Open()
    {
        if (int ms = AudioOut::testOpenDelayMs.load()) Sleep(ms);
        if (AudioOut::testFailOpens.load() > 0) { --AudioOut::testFailOpens; SetError("no audio output device (test)"); return false; }
        WAVEFORMATEX wf = {};
        wf.wFormatTag = WAVE_FORMAT_IEEE_FLOAT;
        wf.nChannels = 2;
        wf.nSamplesPerSec = sampleRate;
        wf.wBitsPerSample = 32;
        wf.nBlockAlign = 8;
        wf.nAvgBytesPerSec = sampleRate * 8;
        cb.failed = false;
        ecb.voice = &cb;
        HRESULT hr;
        if (FAILED(hr = XAudio2Create(&xa, 0, XAUDIO2_DEFAULT_PROCESSOR))) { xa = nullptr; SetError(Hr("XAudio2Create failed", hr)); return false; }
        xa->RegisterForCallbacks(&ecb);
        if (FAILED(hr = xa->CreateMasteringVoice(&master))) { master = nullptr; SetError(Hr("no audio output device", hr)); Close(); return false; }
        if (FAILED(hr = xa->CreateSourceVoice(&voice, &wf, 0, 2.0f, &cb))) { voice = nullptr; SetError(Hr("CreateSourceVoice failed", hr)); Close(); return false; }
        if (FAILED(hr = voice->Start())) { SetError(Hr("voice Start failed", hr)); Close(); return false; }
        SetError("");
        return true;
    }
    void Close()
    {
        if (voice) { voice->DestroyVoice(); voice = nullptr; }
        if (master) { master->DestroyVoice(); master = nullptr; }
        if (xa) { xa->UnregisterForCallbacks(&ecb); xa->Release(); xa = nullptr; }
    }

    // No device at the first open, or one lost later: the same loop opens it again once a second.
    void Main()
    {
        HRESULT hrCo = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        healthy = Open();
        SetEvent(ready);

        const int kBuffers = 4;
        std::vector<std::vector<float>> bufs(kBuffers, std::vector<float>(block * 2));
        int next = 0;
        Timing timing;
        size_t measured = 0;
        LARGE_INTEGER frequency{};
        if (diagnostics) QueryPerformanceFrequency(&frequency);
        ULONGLONG retryAt = GetTickCount64() + 1000;
        while (run) {
            if (!voice) {   // none yet, or lost: try to open the device again once a second
                if (GetTickCount64() >= retryAt) {
                    if (Open()) { healthy = true; next = 0; measured = 0; continue; }
                    retryAt = GetTickCount64() + 1000;
                }
                Sleep(50);
                continue;
            }
            if (cb.failed) {
                Close();
                healthy = false;
                SetError("audio device lost: reopening");
                retryAt = GetTickCount64() + 1000;
                continue;
            }
            XAUDIO2_VOICE_STATE st;
            voice->GetState(&st, XAUDIO2_VOICE_NOSAMPLESPLAYED);
            for (UINT32 q = st.BuffersQueued; q < 3; ++q) {
                std::vector<float>& b = bufs[next];
                LARGE_INTEGER begin, end;
                if (diagnostics) QueryPerformanceCounter(&begin);
                render(b.data(), block);
                if (diagnostics) {
                    QueryPerformanceCounter(&end);
                    timing.renderMs[measured++] = 1000.0 * (end.QuadPart - begin.QuadPart) / frequency.QuadPart;
                    if (measured == timing.renderMs.size()) {
                        measured = 0;
                        if (!timingReady.load(std::memory_order_acquire)) {
                            XAUDIO2_PERFORMANCE_DATA stats{};
                            xa->GetPerformanceData(&stats);
                            timing.deviceGlitches = stats.GlitchesSinceEngineStarted;
                            timing.endWallS = (double)end.QuadPart / frequency.QuadPart;
                            published = timing;
                            timingReady.store(true, std::memory_order_release);
                        }
                    }
                }
                XAUDIO2_BUFFER xb = {};
                xb.AudioBytes = block * 8;
                xb.pAudioData = reinterpret_cast<const BYTE*>(b.data());
                HRESULT hr = voice->SubmitSourceBuffer(&xb);
                if (FAILED(hr)) { SetError(Hr("SubmitSourceBuffer failed", hr)); cb.failed = true; break; }
                next = (next + 1) % kBuffers;
            }
            if (!cb.failed) WaitForSingleObject(cb.event, 50);
        }
        if (voice) voice->Stop();
        Close();
        healthy = false;
        if (SUCCEEDED(hrCo)) CoUninitialize();
    }
};

std::atomic<int> AudioOut::testFailOpens{0}, AudioOut::testOpenDelayMs{0};

AudioOut::~AudioOut() { stop(); }

bool AudioOut::start(RenderFn fn, int sampleRate, int blockFrames, bool diagnostics)
{
    std::lock_guard<std::mutex> lifecycle(lifecycle_);
    stopWorker();
    auto im = std::make_shared<Impl>();
    im->render = std::move(fn);
    im->diagnostics = diagnostics;
    im->sampleRate = sampleRate;
    im->block = blockFrames;
    {
        std::lock_guard<std::mutex> g(state_);
        error_.clear();
        impl_ = im;
    }
    im->thread = std::thread([im] {
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
        im->Main();
    });
    // At most 5 s. Either way the worker runs on: a device that wasn't there (or was slow) is picked up when it is.
    const DWORD w = WaitForSingleObject(im->ready, 5000);
    if (w == WAIT_OBJECT_0 && im->healthy) return true;
    std::lock_guard<std::mutex> state(state_);
    if (w != WAIT_OBJECT_0) error_ = "audio device slow to open (still trying)";
    else {
        std::lock_guard<std::mutex> g(im->errLock);
        error_ = im->error + " (retrying once a second)";
    }
    return false;
}

bool AudioOut::healthy() const { std::lock_guard<std::mutex> g(state_); return impl_ && impl_->healthy.load(); }

bool AudioOut::takeTiming(Timing& timing)
{
    std::lock_guard<std::mutex> g(state_);
    if (!impl_ || !impl_->timingReady.load(std::memory_order_acquire)) return false;
    timing = impl_->published;
    impl_->timingReady.store(false, std::memory_order_release);
    return true;
}

std::string AudioOut::status() const
{
    std::lock_guard<std::mutex> state(state_);
    if (!impl_) return error_.empty() ? "stopped" : error_;
    std::lock_guard<std::mutex> g(impl_->errLock);
    return impl_->healthy ? "ok" : impl_->error;
}

void AudioOut::stop()
{
    std::lock_guard<std::mutex> lifecycle(lifecycle_);
    stopWorker();
}

std::string AudioOut::error() const
{
    std::lock_guard<std::mutex> g(state_);
    return error_;
}

void AudioOut::stopWorker()
{
    std::shared_ptr<Impl> im;
    {
        std::lock_guard<std::mutex> g(state_);
        im = std::move(impl_);
    }
    if (!im) return;
    im->run = false;
    if (im->thread.joinable()) im->thread.join();
}

}
