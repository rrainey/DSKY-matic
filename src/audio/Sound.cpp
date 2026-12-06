#include "Sound.h"

#include <AL/al.h>
#include <AL/alc.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace dso;

namespace {

static uint16_t read_u16_le(const uint8_t *p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

static uint32_t read_u32_le(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

// Minimal uncompressed PCM RIFF/WAVE loader (8/16-bit, mono/stereo) so
// dskymatic_audio depends only on OpenAL without needing libalut.
static bool load_pcm_wav(const std::string &path, ALenum &out_format,
                         ALsizei &out_freq, std::vector<uint8_t> &out_pcm) {
  std::FILE *fp = std::fopen(path.c_str(), "rb");
  if (!fp) return false;

  std::fseek(fp, 0, SEEK_END);
  long fsize = std::ftell(fp);
  std::fseek(fp, 0, SEEK_SET);
  if (fsize < 44) {
    std::fclose(fp);
    return false;
  }

  std::vector<uint8_t> buf(static_cast<size_t>(fsize));
  const size_t got = std::fread(buf.data(), 1, buf.size(), fp);
  std::fclose(fp);
  if (got < 44) return false;

  if (std::memcmp(buf.data(), "RIFF", 4) != 0 ||
      std::memcmp(buf.data() + 8, "WAVE", 4) != 0) {
    return false;
  }

  bool have_fmt = false;
  bool have_data = false;
  uint16_t audio_fmt = 0;
  uint16_t channels = 0;
  uint32_t sample_rate = 0;
  uint16_t bits_per_sample = 0;

  size_t pos = 12;
  while (pos + 8 <= got) {
    const uint8_t *hdr = buf.data() + pos;
    const uint32_t chunk_sz = read_u32_le(hdr + 4);
    const size_t data_pos = pos + 8;
    if (data_pos > got) break;
    const size_t avail = got - data_pos;
    const size_t use_sz = chunk_sz <= avail ? chunk_sz : avail;

    if (std::memcmp(hdr, "fmt ", 4) == 0 && use_sz >= 16) {
      const uint8_t *f = buf.data() + data_pos;
      audio_fmt = read_u16_le(f + 0);
      channels = read_u16_le(f + 2);
      sample_rate = read_u32_le(f + 4);
      bits_per_sample = read_u16_le(f + 14);
      have_fmt = true;
    } else if (std::memcmp(hdr, "data", 4) == 0 && use_sz > 0) {
      out_pcm.assign(buf.data() + data_pos, buf.data() + data_pos + use_sz);
      have_data = true;
    }

    // Chunks are word-aligned (padded to even byte boundary).
    size_t step = static_cast<size_t>(chunk_sz) + (chunk_sz & 1u);
    if (data_pos + step <= pos) break;
    pos = data_pos + step;
  }

  if (!have_fmt || !have_data || audio_fmt != 1 || sample_rate == 0) {
    return false;
  }

  if (channels == 1 && bits_per_sample == 8) {
    out_format = AL_FORMAT_MONO8;
  } else if (channels == 1 && bits_per_sample == 16) {
    out_format = AL_FORMAT_MONO16;
  } else if (channels == 2 && bits_per_sample == 8) {
    out_format = AL_FORMAT_STEREO8;
  } else if (channels == 2 && bits_per_sample == 16) {
    out_format = AL_FORMAT_STEREO16;
  } else {
    return false;
  }

  out_freq = static_cast<ALsizei>(sample_rate);
  return true;
}

}  // namespace

Sound::Sound(ALuint source) {
  m_buffer = 0;
  m_source = source;
}

Sound::~Sound(void) {
  if (alcGetCurrentContext()) {
    Stop();
    if (m_source != 0) {
      alSourcei(m_source, AL_BUFFER, 0);
    }
    if (m_buffer != 0) {
      alDeleteBuffers(1, &m_buffer);
      m_buffer = 0;
    }
  }
}

bool Sound::Load(const std::string &strPath) {
  return LoadALData(strPath) == AL_TRUE;
}

void Sound::Play(bool bLoop) {
  if (!m_source || !m_buffer) return;
  alSourceRewind(m_source);
  alSourcei(m_source, AL_LOOPING, bLoop ? AL_TRUE : AL_FALSE);
  alSourcePlay(m_source);
}

void Sound::Stop() {
  if (!m_source) return;
  alSourceStop(m_source);
  alSourceRewind(m_source);
}

void Sound::SetGain(float gain) {
  if (!m_source) return;
  if (gain < 0.0f) gain = 0.0f;
  alSourcef(m_source, AL_GAIN, gain);
}

ALboolean Sound::LoadALData(const std::string &strPath) {
  if (!alcGetCurrentContext() || m_source == 0) return AL_FALSE;

  ALenum format = 0;
  ALsizei freq = 0;
  std::vector<uint8_t> pcm;
  if (!load_pcm_wav(strPath, format, freq, pcm)) {
    return AL_FALSE;
  }

  alGetError();
  alGenBuffers(1, &m_buffer);
  if (alGetError() != AL_NO_ERROR || m_buffer == 0) {
    m_buffer = 0;
    return AL_FALSE;
  }

  alBufferData(m_buffer, format, pcm.data(),
               static_cast<ALsizei>(pcm.size()), freq);
  if (alGetError() != AL_NO_ERROR) {
    alDeleteBuffers(1, &m_buffer);
    m_buffer = 0;
    return AL_FALSE;
  }

  alSourcei(m_source, AL_BUFFER, static_cast<ALint>(m_buffer));
  if (alGetError() != AL_NO_ERROR) {
    alDeleteBuffers(1, &m_buffer);
    m_buffer = 0;
    return AL_FALSE;
  }

  return AL_TRUE;
}
