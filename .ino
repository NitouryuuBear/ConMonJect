#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL343.h>
#include <Adafruit_MAX31865.h>
#include <math.h>

// =====================================================
// 1. KONFIGURASI PIN ESP32-S3
// =====================================================

// Pin I2C untuk dua sensor ADXL343/ADXL345.
#define I2C_SDA 8
#define I2C_SCL 9

// Alamat I2C sensor sisi Drive End motor.
#define MOTOR_DE_ADDRESS 0x53

// Alamat I2C sensor sisi Non-Drive End motor.
#define MOTOR_NDE_ADDRESS 0x1D

// Pin software SPI untuk MAX31865.
#define MAX31865_CS   10 //CS
#define MAX31865_MOSI 11 //SDI
#define MAX31865_CLK  12 //CLK
#define MAX31865_MISO 13 //SDO


// =====================================================
// 2. KONFIGURASI PT100 DAN MAX31865
// =====================================================

// Nilai tahanan nominal PT100 pada temperatur 0 °C.
#define RTD_NOMINAL_OHMS 100.0f

// Nilai resistor referensi pada modul MAX31865 PT100.
//
// Modul Adafruit dan banyak modul PT100 menggunakan
// resistor referensi 430 ohm.
//
// Periksa resistor pada modul. Kode "4300" berarti
// 430 ohm, sedangkan "4301" berarti 4300 ohm.
#define RTD_REFERENCE_OHMS 430.0f

// PT100 yang digunakan adalah versi 3-wire.
#define RTD_WIRE_MODE MAX31865_3WIRE


// =====================================================
// 3. KONFIGURASI SAMPLING VIBRASI
// =====================================================

// Target sampling 200 sampel per detik.
const float SAMPLE_RATE_HZ = 200.0f;

// Interval antar-sampel dalam mikrodetik.
const uint32_t SAMPLE_INTERVAL_US =
  (uint32_t)(1000000.0f / SAMPLE_RATE_HZ);

// Jumlah sampel dalam satu window.
const uint16_t SAMPLE_COUNT = 400;

// Sampel awal yang tidak dimasukkan ke RMS.
const uint16_t SETTLING_SAMPLES = 40;

// Cutoff high-pass filter acceleration dan velocity.
const float HPF_CUTOFF_HZ = 10.0f;


// =====================================================
// 4. KONFIGURASI RPM MOTOR
// =====================================================

// RPM sementara/manual.
//
// Ketika RPM VFD sudah tersedia, nilai ini harus
// diperbarui menggunakan RPM aktual.
float motorRPM = 1200.0f;

// Batas minimum RPM untuk perhitungan displacement.
const float MINIMUM_VALID_RPM = 60.0f;


// =====================================================
// 5. OBJEK SENSOR
// =====================================================

// ADXL dibuat dalam mode software I2C.
// Sensor accelerometer sisi DE motor.
Adafruit_ADXL343 adxlMotorDE =
  Adafruit_ADXL343(1001, &Wire);

// Sensor accelerometer sisi NDE motor.
Adafruit_ADXL343 adxlMotorNDE =
  Adafruit_ADXL343(1002, &Wire);

// MAX31865 dibuat dalam mode software SPI.
Adafruit_MAX31865 max31865 =
  Adafruit_MAX31865(
    MAX31865_CS,
    MAX31865_MOSI,
    MAX31865_MISO,
    MAX31865_CLK
  );


// =====================================================
// 6. STRUKTUR DATA TEMPERATUR
// =====================================================

struct TemperatureResult {

  // Temperatur hasil pembacaan PT100.
  float temperatureC;

  // Nilai tahanan PT100.
  float resistanceOhms;

  // Nilai RTD raw 15-bit dari MAX31865.
  uint16_t rawRTD;

  // Register fault MAX31865.
  uint8_t faultCode;

  // Status pembacaan temperatur.
  bool valid;
};


// =====================================================
// 7. STRUKTUR HIGH-PASS FILTER
// =====================================================

struct HighPassFilter {
  float previousInput;
  float previousOutput;
  bool initialized;
};


// =====================================================
// 8. STRUKTUR PROCESSOR SATU SUMBU
// =====================================================

struct AxisProcessor {

  // Filter acceleration.
  HighPassFilter accelerationHPF;

  // Acceleration terfilter sebelumnya.
  float previousFilteredAcceleration;

  // Velocity hasil integrasi dalam m/s.
  float integratedVelocity;

  // Filter velocity untuk mengurangi drift.
  HighPassFilter velocityHPF;

  // Akumulator kuadrat velocity.
  double sumVelocitySquared;

  // Peak absolut velocity.
  float peakVelocity;

  // Jumlah sampel valid.
  uint32_t validSamples;
};


// =====================================================
// 9. STRUKTUR PROCESSOR TIGA SUMBU
// =====================================================

struct EquipmentProcessor {
  AxisProcessor x;
  AxisProcessor y;
  AxisProcessor z;
};


// =====================================================
// 10. STRUKTUR HASIL VIBRASI
// =====================================================

struct VelocityResult {

  // Velocity RMS setiap sumbu dalam mm/s.
  float rmsX_mm_s;
  float rmsY_mm_s;
  float rmsZ_mm_s;

  // Resultan Velocity RMS dalam mm/s.
  float resultantRMS_mm_s;

  // Peak velocity setiap sumbu dalam mm/s.
  float peakX_mm_s;
  float peakY_mm_s;
  float peakZ_mm_s;

  // Estimated Displacement RMS dalam mm.
  float displacementRMS_X_mm;
  float displacementRMS_Y_mm;
  float displacementRMS_Z_mm;

  // Resultan Estimated Displacement RMS dalam mm.
  float resultantDisplacementRMS_mm;

  // RPM yang digunakan.
  float rpmUsed;

  // Frekuensi mekanis 1X RPM.
  float runningFrequencyHz;

  // Status displacement.
  bool displacementValid;

  // Jumlah sampel valid.
  uint32_t validSamples;

  // Sampling rate aktual.
  float actualSampleRate;
};


// Processor sensor DE motor.
EquipmentProcessor motorDEProcessor;

// Processor sensor NDE motor.
EquipmentProcessor motorNDEProcessor;


// =====================================================
// 11. RESET HIGH-PASS FILTER
// =====================================================

void resetHighPassFilter(HighPassFilter &filter) {
  filter.previousInput = 0.0f;
  filter.previousOutput = 0.0f;
  filter.initialized = false;
}


// =====================================================
// 12. RESET PROCESSOR SUMBU
// =====================================================

void resetAxisProcessor(AxisProcessor &axis) {

  resetHighPassFilter(axis.accelerationHPF);

  axis.previousFilteredAcceleration = 0.0f;
  axis.integratedVelocity = 0.0f;

  resetHighPassFilter(axis.velocityHPF);

  axis.sumVelocitySquared = 0.0;
  axis.peakVelocity = 0.0f;
  axis.validSamples = 0;
}


// =====================================================
// 13. RESET PROCESSOR TIGA SUMBU
// =====================================================

void resetEquipmentProcessor(
  EquipmentProcessor &equipment
) {
  resetAxisProcessor(equipment.x);
  resetAxisProcessor(equipment.y);
  resetAxisProcessor(equipment.z);
}


// =====================================================
// 14. HIGH-PASS FILTER
// =====================================================

float applyHighPassFilter(
  HighPassFilter &filter,
  float input,
  float dt,
  float cutoffHz
) {

  if (!filter.initialized) {
    filter.previousInput = input;
    filter.previousOutput = 0.0f;
    filter.initialized = true;
    return 0.0f;
  }

  float rc =
    1.0f / (2.0f * PI * cutoffHz);

  float alpha =
    rc / (rc + dt);

  float output =
    alpha *
    (
      filter.previousOutput +
      input -
      filter.previousInput
    );

  filter.previousInput = input;
  filter.previousOutput = output;

  return output;
}


// =====================================================
// 15. PENGOLAHAN SATU SUMBU
// =====================================================

float processAxisSample(
  AxisProcessor &axis,
  float rawAcceleration,
  float dt,
  bool includeInRMS
) {

  // Mengurangi gravitasi, offset, dan drift rendah.
  float filteredAcceleration =
    applyHighPassFilter(
      axis.accelerationHPF,
      rawAcceleration,
      dt,
      HPF_CUTOFF_HZ
    );

  // Integrasi trapezoidal acceleration menjadi velocity.
  axis.integratedVelocity +=
    0.5f *
    (
      filteredAcceleration +
      axis.previousFilteredAcceleration
    ) *
    dt;

  axis.previousFilteredAcceleration =
    filteredAcceleration;

  // High-pass filter pada velocity untuk
  // mengurangi drift hasil integrasi.
  float filteredVelocity_m_s =
    applyHighPassFilter(
      axis.velocityHPF,
      axis.integratedVelocity,
      dt,
      HPF_CUTOFF_HZ
    );

  // Konversi m/s ke mm/s.
  float filteredVelocity_mm_s =
    filteredVelocity_m_s * 1000.0f;

  if (includeInRMS) {

    axis.sumVelocitySquared +=
      (double)filteredVelocity_mm_s *
      (double)filteredVelocity_mm_s;

    axis.validSamples++;

    float absoluteVelocity =
      fabs(filteredVelocity_mm_s);

    if (absoluteVelocity > axis.peakVelocity) {
      axis.peakVelocity = absoluteVelocity;
    }
  }

  return filteredVelocity_mm_s;
}


// =====================================================
// 16. PENGOLAHAN TIGA SUMBU
// =====================================================

void processEquipmentSample(
  EquipmentProcessor &equipment,
  float accelerationX,
  float accelerationY,
  float accelerationZ,
  float dt,
  bool includeInRMS
) {

  processAxisSample(
    equipment.x,
    accelerationX,
    dt,
    includeInRMS
  );

  processAxisSample(
    equipment.y,
    accelerationY,
    dt,
    includeInRMS
  );

  processAxisSample(
    equipment.z,
    accelerationZ,
    dt,
    includeInRMS
  );
}


// =====================================================
// 17. KONVERSI VELOCITY KE DISPLACEMENT
// =====================================================

float calculateDisplacementRMS_mm(
  float velocityRMS_mm_s,
  float rpm
) {

  if (rpm < MINIMUM_VALID_RPM) {
    return 0.0f;
  }

  float runningFrequencyHz =
    rpm / 60.0f;

  return velocityRMS_mm_s /
    (
      2.0f *
      PI *
      runningFrequencyHz
    );
}


// =====================================================
// 18. MENGHITUNG HASIL VIBRASI
// =====================================================

VelocityResult calculateVelocityResult(
  EquipmentProcessor &equipment,
  float actualSampleRate,
  float equipmentRPM
) {

  VelocityResult result = {};

  uint32_t count =
    equipment.x.validSamples;

  result.validSamples = count;
  result.actualSampleRate = actualSampleRate;
  result.rpmUsed = equipmentRPM;

  if (count == 0) {
    return result;
  }

  result.rmsX_mm_s =
    sqrt(
      equipment.x.sumVelocitySquared /
      count
    );

  result.rmsY_mm_s =
    sqrt(
      equipment.y.sumVelocitySquared /
      count
    );

  result.rmsZ_mm_s =
    sqrt(
      equipment.z.sumVelocitySquared /
      count
    );

  result.resultantRMS_mm_s =
    sqrt(
      result.rmsX_mm_s * result.rmsX_mm_s +
      result.rmsY_mm_s * result.rmsY_mm_s +
      result.rmsZ_mm_s * result.rmsZ_mm_s
    );

  result.peakX_mm_s =
    equipment.x.peakVelocity;

  result.peakY_mm_s =
    equipment.y.peakVelocity;

  result.peakZ_mm_s =
    equipment.z.peakVelocity;

  if (equipmentRPM >= MINIMUM_VALID_RPM) {

    result.runningFrequencyHz =
      equipmentRPM / 60.0f;

    result.displacementRMS_X_mm =
      calculateDisplacementRMS_mm(
        result.rmsX_mm_s,
        equipmentRPM
      );

    result.displacementRMS_Y_mm =
      calculateDisplacementRMS_mm(
        result.rmsY_mm_s,
        equipmentRPM
      );

    result.displacementRMS_Z_mm =
      calculateDisplacementRMS_mm(
        result.rmsZ_mm_s,
        equipmentRPM
      );

    result.resultantDisplacementRMS_mm =
      calculateDisplacementRMS_mm(
        result.resultantRMS_mm_s,
        equipmentRPM
      );

    result.displacementValid = true;

  } else {

    result.runningFrequencyHz = 0.0f;
    result.displacementValid = false;
  }

  return result;
}


// =====================================================
// 19. MEMBACA PT100 MELALUI MAX31865
// =====================================================

TemperatureResult readPT100Temperature() {

  TemperatureResult result = {};

  // Membaca data RTD raw.
  //
  // Library mengembalikan nilai 15-bit karena
  // bit paling rendah pada register digunakan
  // sebagai indikator fault.
  result.rawRTD = max31865.readRTD();

  // Menghitung tahanan PT100.
  //
  // Rumus:
  //
  // R_RTD = rawRTD / 32768 x R_reference
  float ratio =
    result.rawRTD / 32768.0f;

  result.resistanceOhms =
    ratio * RTD_REFERENCE_OHMS;

  // Membaca register fault MAX31865.
  result.faultCode =
    max31865.readFault();

  // Jika tidak ada fault, temperatur dianggap valid.
  if (result.faultCode == 0) {

    // Library menghitung temperatur PT100 menggunakan
    // parameter tahanan nominal dan resistor referensi.
    result.temperatureC =
      max31865.temperature(
        RTD_NOMINAL_OHMS,
        RTD_REFERENCE_OHMS
      );

    result.valid = true;

  } else {

    result.temperatureC = 0.0f;
    result.valid = false;

    // Menghapus fault agar pembacaan berikutnya
    // dapat dilakukan kembali.
    max31865.clearFault();
  }

  return result;
}


// =====================================================
// 20. MENAMPILKAN FAULT MAX31865
// =====================================================

void printMAX31865Fault(uint8_t fault) {

  Serial.print("MAX31865 Fault       : 0x");
  Serial.println(fault, HEX);

  if (fault & MAX31865_FAULT_HIGHTHRESH) {
    Serial.println(
      "- RTD melewati batas temperatur atas."
    );
  }

  if (fault & MAX31865_FAULT_LOWTHRESH) {
    Serial.println(
      "- RTD melewati batas temperatur bawah."
    );
  }

  if (fault & MAX31865_FAULT_REFINLOW) {
    Serial.println(
      "- REFIN- lebih besar dari 0.85 x bias."
    );
  }

  if (fault & MAX31865_FAULT_REFINHIGH) {
    Serial.println(
      "- REFIN- lebih kecil dari 0.85 x bias."
    );
  }

  if (fault & MAX31865_FAULT_RTDINLOW) {
    Serial.println(
      "- RTDIN- lebih kecil dari 0.85 x bias."
    );
  }

  if (fault & MAX31865_FAULT_OVUV) {
    Serial.println(
      "- Tegangan MAX31865 terlalu tinggi/rendah."
    );
  }
}


// =====================================================
// 21. MENAMPILKAN HASIL TEMPERATUR
// =====================================================

void printTemperatureResult(
  const TemperatureResult &result
) {

  Serial.println("----------------------------------------");
  Serial.println("PT100 TEMPERATUR MOTOR");
  Serial.println("----------------------------------------");

  //Serial.print("RTD Raw               : ");
  //Serial.println(result.rawRTD);

  Serial.print("Resistance PT100      : ");
  Serial.print(result.resistanceOhms, 3);
  Serial.println(" ohm");

  if (result.valid) {

    Serial.print("Temperature           : ");
    Serial.print(result.temperatureC, 2);
    Serial.println(" °C");

    Serial.println(
      "Status PT100          : NORMAL"
    );

  } else {

    Serial.println(
      "Temperature           : TIDAK VALID"
    );

    Serial.println(
      "Status PT100          : FAULT"
    );

    printMAX31865Fault(result.faultCode);
  }
}


// =====================================================
// 22. PENGAMBILAN SATU WINDOW VIBRASI
// =====================================================

void acquireAndProcessWindow(
  float &actualSampleRate
) {

  sensors_event_t motorDEEvent;
  sensors_event_t motorNDEEvent;

  resetEquipmentProcessor(motorDEProcessor);
  resetEquipmentProcessor(motorNDEProcessor);

  uint32_t windowStartUs = micros();
  uint32_t previousSampleUs = windowStartUs;

  for (uint16_t i = 0; i < SAMPLE_COUNT; i++) {

    uint32_t sampleStartUs = micros();

    float dt;

    if (i == 0) {

      dt = 1.0f / SAMPLE_RATE_HZ;

    } else {

      dt =
        (sampleStartUs - previousSampleUs) /
        1000000.0f;
    }

    previousSampleUs = sampleStartUs;

    bool motorDE_OK =
      adxlMotorDE.getEvent(&motorDEEvent);

    bool motorNDE_OK =
      adxlMotorNDE.getEvent(&motorNDEEvent);

    bool includeInRMS =
      (i >= SETTLING_SAMPLES);

    if (motorDE_OK) {

      processEquipmentSample(
        motorDEProcessor,
        motorDEEvent.acceleration.x,
        motorDEEvent.acceleration.y,
        motorDEEvent.acceleration.z,
        dt,
        includeInRMS
      );
    }

    if (motorNDE_OK) {

      processEquipmentSample(
        motorNDEProcessor,
        motorNDEEvent.acceleration.x,
        motorNDEEvent.acceleration.y,
        motorNDEEvent.acceleration.z,
        dt,
        includeInRMS
      );
    }

    while (
      (micros() - sampleStartUs) <
      SAMPLE_INTERVAL_US
    ) {
      delayMicroseconds(10);
    }
  }

  uint32_t windowDurationUs =
    micros() - windowStartUs;

  float windowDurationSeconds =
    windowDurationUs / 1000000.0f;

  actualSampleRate =
    SAMPLE_COUNT / windowDurationSeconds;
}


// =====================================================
// 23. MENAMPILKAN HASIL VIBRASI
// =====================================================

void printVelocityResult(
  const char *equipmentName,
  const VelocityResult &result
) {

  Serial.println("----------------------------------------");
  Serial.println(equipmentName);
  Serial.println("----------------------------------------");

  Serial.print("Velocity RMS X       : ");
  Serial.print(result.rmsX_mm_s, 4);
  Serial.println(" mm/s");

  Serial.print("Velocity RMS Y       : ");
  Serial.print(result.rmsY_mm_s, 4);
  Serial.println(" mm/s");

  Serial.print("Velocity RMS Z       : ");
  Serial.print(result.rmsZ_mm_s, 4);
  Serial.println(" mm/s");

  //Serial.print("Resultant RMS        : ");
  //Serial.print(result.resultantRMS_mm_s, 4);
  //Serial.println(" mm/s");

  //Serial.print("Peak X               : ");
  //Serial.print(result.peakX_mm_s, 4);
  //erial.println(" mm/s");

  //Serial.print("Peak Y               : ");
  //Serial.print(result.peakY_mm_s, 4);
  //Serial.println(" mm/s");

  //Serial.print("Peak Z               : ");
  //Serial.print(result.peakZ_mm_s, 4);
  //Serial.println(" mm/s");

  //Serial.print("RPM digunakan        : ");
  //Serial.print(result.rpmUsed, 1);
  //Serial.println(" RPM");

  Serial.print("Frekuensi putaran 1X : ");
  Serial.print(result.runningFrequencyHz, 2);
  Serial.println(" Hz");

  if (result.displacementValid) {

    Serial.println();
    Serial.println("Displacement RMS:");

    Serial.print("Displacement RMS X   : ");
    Serial.print(result.displacementRMS_X_mm, 4);
    Serial.println(" mm");

    Serial.print("Displacement RMS Y   : ");
    Serial.print(result.displacementRMS_Y_mm, 4);
    Serial.println(" mm");

    Serial.print("Displacement RMS Z   : ");
    Serial.print(result.displacementRMS_Z_mm, 4);
    Serial.println(" mm");

    Serial.print("Resultant Disp. RMS  : ");
    Serial.print(
      result.resultantDisplacementRMS_mm,
      4
    );
    Serial.println(" mm");

  } else {

    Serial.println(
      "Displacement         : TIDAK VALID"
    );
  }

  Serial.print("Sampel valid         : ");
  Serial.println(result.validSamples);

  Serial.print("Sampling aktual      : ");
  Serial.print(result.actualSampleRate, 2);
  Serial.println(" Hz");
}


// =====================================================
// 24. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(3000);

  Serial.println();
  Serial.println("========================================");
  Serial.println("MOTOR CONDITION MONITORING");
  Serial.println("ESP32-S3");
  Serial.println("2 x ADXL343/ADXL345");
  Serial.println("1 x MAX31865 + PT100 3-WIRE");
  Serial.println("========================================");

  // Memulai komunikasi I2C.
  Wire.begin(I2C_SDA, I2C_SCL);

  // Clock I2C 400 kHz.
  Wire.setClock(400000);

  // Timeout I2C.
  Wire.setTimeOut(100);


  // ---------------------------------------------------
  // INISIALISASI ADXL DE
  // ---------------------------------------------------

  if (!adxlMotorDE.begin(MOTOR_DE_ADDRESS)) {

    Serial.println(
      "ERROR: ADXL sisi DE tidak ditemukan."
    );

    while (true) {
      delay(1000);
    }
  }


  // ---------------------------------------------------
  // INISIALISASI ADXL NDE
  // ---------------------------------------------------

  if (!adxlMotorNDE.begin(MOTOR_NDE_ADDRESS)) {

    Serial.println(
      "ERROR: ADXL sisi NDE tidak ditemukan."
    );

    while (true) {
      delay(1000);
    }
  }


  // ---------------------------------------------------
  // KONFIGURASI ADXL
  // ---------------------------------------------------

  adxlMotorDE.setRange(ADXL343_RANGE_2_G);
  adxlMotorNDE.setRange(ADXL343_RANGE_2_G);

  adxlMotorDE.setDataRate(
    ADXL343_DATARATE_200_HZ
  );

  adxlMotorNDE.setDataRate(
    ADXL343_DATARATE_200_HZ
  );


  // ---------------------------------------------------
  // INISIALISASI MAX31865
  // ---------------------------------------------------

  // Mengaktifkan MAX31865 dalam mode PT100 3-wire.
  max31865.begin(RTD_WIRE_MODE);

  // Bersihkan fault lama jika ada.
  max31865.clearFault();


  // ---------------------------------------------------
  // INFORMASI SISTEM
  // ---------------------------------------------------

  Serial.print("Device ID Motor DE  : 0x");
  Serial.println(
    adxlMotorDE.getDeviceID(),
    HEX
  );

  Serial.print("Device ID Motor NDE : 0x");
  Serial.println(
    adxlMotorNDE.getDeviceID(),
    HEX
  );

  Serial.print("Sampling target     : ");
  Serial.print(SAMPLE_RATE_HZ, 1);
  Serial.println(" Hz");

  Serial.print("HPF cutoff          : ");
  Serial.print(HPF_CUTOFF_HZ, 1);
  Serial.println(" Hz");

  Serial.print("RPM sementara       : ");
  Serial.print(motorRPM, 1);
  Serial.println(" RPM");

  Serial.println("MAX31865            : PT100 3-wire");
  Serial.println("MAX31865 interface  : Software SPI");

  Serial.println();
  Serial.println("Sistem siap.");
}


// =====================================================
// 25. LOOP UTAMA
// =====================================================

void loop() {

  float actualSampleRate = 0.0f;

  // Membaca vibrasi selama satu window.
  acquireAndProcessWindow(actualSampleRate);

  // Menghitung hasil sisi DE.
  VelocityResult motorDEResult =
    calculateVelocityResult(
      motorDEProcessor,
      actualSampleRate,
      motorRPM
    );

  // Menghitung hasil sisi NDE.
  VelocityResult motorNDEResult =
    calculateVelocityResult(
      motorNDEProcessor,
      actualSampleRate,
      motorRPM
    );

  // Membaca temperatur setelah akuisisi vibrasi selesai.
  //
  // Pembacaan temperatur tidak dimasukkan ke dalam
  // loop sampling 200 Hz agar transaksi software SPI
  // tidak mengganggu kestabilan sampling accelerometer.
  TemperatureResult temperatureResult =
    readPT100Temperature();


  // ---------------------------------------------------
  // MENAMPILKAN HASIL
  // ---------------------------------------------------

  Serial.println();
  Serial.println("========================================");
  Serial.println("CONDITION MONITORING MOTOR");
  Serial.println("========================================");

  printVelocityResult(
    "MOTOR BLOWER - DRIVE END (DE)",
    motorDEResult
  );

  printVelocityResult(
    "MOTOR BLOWER - NON-DRIVE END (NDE)",
    motorNDEResult
  );

  printTemperatureResult(
    temperatureResult
  );

  Serial.println("========================================");
  Serial.println();

  delay(500);
}