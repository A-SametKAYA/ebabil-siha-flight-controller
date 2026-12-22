# Ebabil SİHA — Uçuş Kontrol Sistemi (`ebabil-siha-flight-controller`)

ESP32-WROOM-32U tabanlı, **F450** quadcopter platformu için geliştirilmiş uçuş kontrol ve faydalı yük bırakma yazılımı. Proje, çift çekirdekli **FreeRTOS** mimarisi üzerinde **Bluepad32** ile PS4 kumanda kontrolünü, sensör füzyonunu ve döner (revolver) mekanizmalı yük bırakma görevlerini bir araya getirir.

> **Mevcut sürüm:** `ucus_kontrol_v2_9_3/ucus_kontrol_v2_9_3.ino`

---

## Öne Çıkan Özellikler

* **Çift Çekirdekli FreeRTOS Mimarisi:** Haberleşme ve uçuş kontrol döngüleri ayrı çekirdeklerde çalışır.
  * **Core 0:** `Bluepad32` üzerinden PS4 kumanda Bluetooth haberleşmesi ve 100 Hz haberleşme görevi (`commTask`).
  * **Core 1:** 250 Hz uçuş kontrol, PID ve otonom irtifa tutma döngüleri.
* **İrtifa ve Hareket Algılama:** `MPU-6050` (6 eksen IMU) ve `BMP280` (barometrik basınç / irtifa) sensörleriyle I2C üzerinden veri okuma.
* **Faydalı Yük Bırakma Mekanizması:** 4 adet 3 g tüp (1,5 cm × 5,5 cm) kapasiteli, dış dişli ile sürülen 3B baskı döner (revolver) mekanizma kontrolü.
* **Kara Kutu Kaydı:** Uçuş ve telemetri verilerinin kaydı için `LittleFS` dosya sistemi desteği.

---

## Klasör Yapısı

```text
ebabil-siha-flight-controller/
├── ucus_kontrol_v2_9_3/
│   └── ucus_kontrol_v2_9_3.ino   # Ana uçuş kontrol yazılımı (v2.9.3)
└── README.md
```

---

## Donanım Bileşenleri

| Kategori | Bileşen | Açıklama |
| :--- | :--- | :--- |
| **Gövde** | F450 Quadcopter Şasisi | 15 cm yerden yükseklikli özel iniş takımları |
| **Mikrodenetleyici** | ESP32-WROOM-32U | Harici 2.4 GHz PCB anten bağlantılı |
| **Motor** | XA-2212 980KV (×4) | Fırçasız motorlar |
| **Sürücü (ESC)** | 30A ESC (×4) | Motor hız kontrol üniteleri |
| **Pervane** | 10×4.5 (1045) | Quadcopter pervane seti |
| **Hareket Sensörü** | MPU-6050 | 6 eksen jiroskop ve ivmeölçer (I2C) |
| **İrtifa Sensörü** | BMP280 | Barometrik basınç ve irtifa sensörü (I2C) |
| **Güç Yönetimi** | 3S LiPo + LM2596 | Ana batarya ve ayarlanabilir voltaj regülatörü |
| **Aktüatörler** | 9 g SG90 Servo (360°) + 180° Düğme Servosu | Faydalı yük bırakma ve mekanizma kontrolü |
| **Kumanda** | Sony PS4 Kontrolcü | Bluetooth (`Bluepad32`) üzerinden kontrol |

---

## Pin Haritası (ESP32-WROOM-32U)

| GPIO Pini | Bağlantı / Görev | Protokol / Tip |
| :--- | :--- | :--- |
| **25, 26, 27, 14** | 4 × 30A ESC sinyal çıkışı | PWM |
| **21** | MPU-6050 ve BMP280 | I2C (`SDA`) |
| **22** | MPU-6050 ve BMP280 | I2C (`SCL`) |
| **13** | 180° düğme servosu | PWM |
| **32** | 360° revolver servosu | PWM |

---

## Mekanik ve 3B Baskı Tasarımı

Özel mekanik parçalar **Autodesk Fusion** (Fusion 360) ile tasarlanıp Gaziantep Üniversitesi FabLab bünyesinde **PETG** filament kullanılarak üretilmiştir:

* **Alt Kapak / Köprü Taşıyıcı:** Üzerinde revolver mekanizmasını taşıyan, `120 mm × 73 mm × 18 mm` iç ölçülere sahip taşıyıcı gövde (regülatör soğutma/erişim açıklığı için uzun kenarları açık, kısa kenarları 20 mm cırt/Velcro bağlantılı).
* **Faydalı Yük Modülü:** 4 adet 3 g tüp (1,5 cm × 5,5 cm) için yatay eksenli revolver haznesi ve dış dişli tahrik muhafazası.
* **Yapısal Parçalar:** Özel iniş takımları, braketler, gövde destekleri ve elektronik muhafaza parçaları.

---

## Kurulum ve Yükleme

1. **Depoyu klonlayın:**
   ```bash
   git clone [https://github.com/A-SametKAYA/ebabil-siha-flight-controller.git](https://github.com/A-SametKAYA/ebabil-siha-flight-controller.git)
   ```
2. **Geliştirme ortamını hazırlayın:**
   * **Arduino IDE** kurun ve ESP32 / **Bluepad32** kart paketini ekleyin.
   * `MPU-6050`, `BMP280` ve `LittleFS` için kullandığınız kütüphanelerin kurulu olduğundan emin olun.
3. **Kodu açın ve yükleyin:**
   * `ucus_kontrol_v2_9_3/ucus_kontrol_v2_9_3.ino` dosyasını Arduino IDE ile açın.
   * Kart olarak ESP32 (`ESP32-WROOM-32U` uyumlu profil) seçip kodu karta yükleyin.
4. **Kumanda eşleştirme:**
   * PS4 kumandayı eşleştirme moduna alarak `Bluepad32` bağlantısını doğrulayın.

---

## Güvenlik ve Test Notları

* ESC kalibrasyonu, motor dönüş yönü kontrolü, I2C sensör doğrulaması ve PS4 bağlantı testlerini **mutlaka pervaneler sökülü** şekilde yapın.
* Bluetooth bağlantı kararlılığı için harici 2.4 GHz anten bağlantısını ve LM2596 besleme/filtreleme hattını uçuş öncesinde kontrol edin.
* İlk yer testlerinden sonra irtifa tutma ve revolver servo hareket sınırlarını yüksüz doğrulayın.

---

## Geliştirici

* **Proje:** Gaziantep Üniversitesi — Robotik ve Yapay Zeka (Bitirme / Tasarım Projesi)
* **GitHub:** [@A-SametKAYA](https://github.com/A-SametKAYA)