/*
* This programme records 10 s audio at 44.1 kHz and computes the spectrogram
* of the audio. The recorded audio is saved as a WAV file and the spectrogram
* is saved as a CSV.
*/



#include <Audio.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>

//audio Setup
AudioInputAnalog         adc1(A9);
AudioRecordQueue         queue1;
AudioAnalyzeFFT1024      fft;
AudioFilterBiquad        hpFilter;         //high-pass filter
AudioConnection          patchCord1(adc1, hpFilter);
AudioConnection          patchCord2(hpFilter, queue1);
AudioConnection          patchCord3(hpFilter, fft);

//config
const int chipSelect = BUILTIN_SDCARD;
const int sampleRate = 44100;
const int durationSec = 10;
const int totalSamples = sampleRate * durationSec;
const int fftSize = 1024;
const int hopSize = 512;
const int maxFrames = (totalSamples - fftSize) / hopSize + 1;

//buffers
EXTMEM int16_t audioBuffer[totalSamples];
EXTMEM float fftMatrix[maxFrames][512];

//state
volatile int writeIndex = 0;
volatile int samplesWritten = 0;
int frameCount = 0;
uint32_t totalFFTTime = 0;

void setup() {
  Serial.begin(9600);
  while (!Serial);

  analogReadResolution(16); //16-bit ADC for better resolution
  AudioMemory(80);          

  Serial.print("Initializing SD card...");
  if (!SD.begin(chipSelect)) {
    Serial.println(" failed!");
    while (1);
  }
  Serial.println(" done.");

  queue1.begin();
  fft.windowFunction(AudioWindowHanning1024);
  hpFilter.setHighpass(0, 100, 0.707); //setHighpass
  Serial.println("Setup complete. Starting recording...");
}

void saveWAV() {
  File file = SD.open("audio.wav", FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open audio.wav");
    return;
  }

  uint32_t dataSize = totalSamples * 2;
  uint32_t chunkSize = dataSize + 36;
  uint32_t byteRate = sampleRate * 2;

  byte header[44] = {
    'R','I','F','F',
    (byte)(chunkSize & 0xff), (byte)((chunkSize >> 8) & 0xff), (byte)((chunkSize >> 16) & 0xff), (byte)((chunkSize >> 24) & 0xff),
    'W','A','V','E','f','m','t',' ',
    16, 0, 0, 0,
    1, 0, 1, 0,
    (byte)(sampleRate & 0xff), (byte)((sampleRate >> 8) & 0xff), (byte)((sampleRate >> 16) & 0xff), (byte)((sampleRate >> 24) & 0xff),
    (byte)(byteRate & 0xff), (byte)((byteRate >> 8) & 0xff), (byte)((byteRate >> 16) & 0xff), (byte)((byteRate >> 24) & 0xff),
    2, 0, 16, 0,
    'd','a','t','a',
    (byte)(dataSize & 0xff), (byte)((dataSize >> 8) & 0xff), (byte)((dataSize >> 16) & 0xff), (byte)((dataSize >> 24) & 0xff)
  };

  file.write(header, 44);
  file.write((byte*)audioBuffer, dataSize);
  file.close();
  Serial.println("Saved audio.wav");
}

void saveToCSVLogMatrix() {
  File csvFile = SD.open("fft_matrix_db.csv", FILE_WRITE);
  if (!csvFile) {
    Serial.println("Failed to open fft_matrix_db.csv");
    return;
  }

  //header
  for (int j = 0; j < 512; j++) {
    csvFile.print("Bin");
    csvFile.print(j);
    if (j < 511) csvFile.print(",");
  }
  csvFile.println();

  for (int i = 0; i < frameCount; i++) {
    for (int j = 0; j < 512; j++) {
      float mag = fftMatrix[i][j];
      float db = 20.0f * log10f(mag + 1e-6f);
      if (db < -80.0f) db = -80.0f;
      csvFile.print(db, 2);
      if (j < 511) csvFile.print(",");
    }
    csvFile.println();
  }

  csvFile.close();
  Serial.println("Saved fft_matrix_db.csv");
}

void loop() {
  while (queue1.available()) {
    int16_t* block = queue1.readBuffer();
    if (!block) continue;

    for (int i = 0; i < AUDIO_BLOCK_SAMPLES; i++) {
      if (samplesWritten < totalSamples) {
        audioBuffer[writeIndex++] = block[i];
        samplesWritten++;
      }
    }

    queue1.freeBuffer();

    if (fft.available() && frameCount < maxFrames) {
      uint32_t t0 = micros();
      for (int j = 0; j < 512; j++) {
        fftMatrix[frameCount][j] = fft.read(j);
      }
      uint32_t t1 = micros();
      totalFFTTime += (t1 - t0);
      frameCount++;
    }

    if (samplesWritten >= totalSamples) {
      Serial.println("Recording complete. Saving...");
      saveWAV();
      saveToCSVLogMatrix();
      Serial.print("Total time computing ");
      Serial.print(frameCount);
      Serial.print(" FFT frames: ");
      Serial.print(totalFFTTime);
      Serial.println(" us");

      Serial.print("Average FFT time per frame: ");
      Serial.print((float)totalFFTTime / frameCount, 2);
      Serial.println(" us");
      while (1);
    }
  }
}
