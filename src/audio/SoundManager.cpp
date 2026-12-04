#include "SoundManager.h"

#include "Sound.h"

#include <AL/al.h>
#include <AL/alc.h>

#include <cstdio>

using namespace dso;

// Position of the listener.
static ALfloat ListenerPos[] = {0.0f, 0.0f, 1.0f};

// Velocity of the listener.
static ALfloat ListenerVel[] = {0.0f, 0.0f, 0.0f};

// Orientation of the listener. (first 3 elements are "at", second 3 are "up")
static ALfloat ListenerOri[] = {0.0f, 0.0f, -1.0f, 0.0f, 1.0f, 0.0f};

static SoundManager *g_pSoundManager = nullptr;

dso::SoundManager *dso::GetSoundManager() { return g_pSoundManager; }

SoundManager::SoundManager(void) {
  m_device = alcOpenDevice(nullptr);
  if (!m_device) {
    std::fprintf(stderr, "audio: alcOpenDevice failed — running silent\n");
    return;
  }

  m_context = alcCreateContext(m_device, nullptr);
  if (!m_context || !alcMakeContextCurrent(m_context)) {
    std::fprintf(stderr, "audio: OpenAL context creation failed — running silent\n");
    if (m_context) {
      alcDestroyContext(m_context);
      m_context = nullptr;
    }
    alcCloseDevice(m_device);
    m_device = nullptr;
    return;
  }

  alGetError();  // clear error state
  alListenerfv(AL_POSITION, ListenerPos);
  alListenerfv(AL_VELOCITY, ListenerVel);
  alListenerfv(AL_ORIENTATION, ListenerOri);

  g_pSoundManager = this;
}

SoundManager::~SoundManager(void) {
  for (auto &kv : m_soundMap) {
    delete kv.second;
  }
  m_soundMap.clear();

  if (m_context) {
    alcMakeContextCurrent(nullptr);
    alcDestroyContext(m_context);
    m_context = nullptr;
  }
  if (m_device) {
    alcCloseDevice(m_device);
    m_device = nullptr;
  }
  if (g_pSoundManager == this) {
    g_pSoundManager = nullptr;
  }
}

const char *SoundManager::openAlErrorToString(int err) {
  switch (err) {
    case AL_NO_ERROR:
      return "AL_NO_ERROR";
    case AL_INVALID_ENUM:
      return "AL_INVALID_ENUM";
    case AL_INVALID_VALUE:
      return "AL_INVALID_VALUE";
    case AL_OUT_OF_MEMORY:
      return "AL_OUT_OF_MEMORY";
    case AL_INVALID_OPERATION:
      return "AL_INVALID_OPERATION";
    default:
      return "Unknown error code";
  }
}
