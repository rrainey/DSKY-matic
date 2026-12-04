#include "SoundSource.h"

#include <AL/al.h>
#include <AL/alc.h>

#include "Sound.h"
#include "SoundManager.h"

using namespace dso;

// Velocity of the source sound.
static ALfloat SourceVel[] = {0.0f, 0.0f, 0.1f};

SoundSource::SoundSource(ALfloat x, ALfloat y, ALfloat z) : m_source(0) {
  if (!alcGetCurrentContext()) return;
  ALfloat sourcePos[3] = {x, y, z};
  alGenSources(1, &m_source);
  if (m_source != 0) {
    alSourcef(m_source, AL_PITCH, 1.0f);
    alSourcef(m_source, AL_GAIN, 1.0f);
    alSourcefv(m_source, AL_POSITION, sourcePos);
    alSourcefv(m_source, AL_VELOCITY, SourceVel);
  }
}

SoundSource::~SoundSource(void) {
  if (alcGetCurrentContext() && m_source != 0) {
    alSourceStop(m_source);
    alSourcei(m_source, AL_BUFFER, 0);
    alDeleteSources(1, &m_source);
    m_source = 0;
  }
}

dso::Sound *SoundSource::CreateSound(void) { return new dso::Sound(m_source); }

dso::Sound *SoundSource::LoadSound(const std::string &strPath) {
  Sound *pResult = new Sound(m_source);
  if (!pResult->Load(strPath)) {
    delete pResult;
    return nullptr;
  }
  return pResult;
}
