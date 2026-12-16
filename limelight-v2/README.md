# Okeanos FTC · Limelight 3A V2

Bu klasör, 16 Aralık 2026 tarihli OnBot Java robot yedeği temel alınarak hazırlandı. Üst dizindeki `onbotjava` ve otomatik yükleme betiği orijinal projenin sürümünü kullanıyor. İki kaynak dizinini aynı projeye topluca yüklemek sınıf çakışmasına yol açar.

## V2 dosyaları

Robot yedeğindeki 47 dosyaya dayanan [OnBot Java klasörü](onbotjava/) 53 kaynak içerir. Aynı yedeği kullanan robotta V2 için gereken değişiklikler aşağıdadır.

- [BioKamera.java](onbotjava/BioKamera.java) Limelight ölçümlerini okur ve uygun koşullarda Pinpoint'e konum yazar.
- [BioPoz.java](onbotjava/BioPoz.java) BIOBUZZ etiket geometrisi, eğim tahmini ve tutarlılık kontrollerini içerir.
- [GamepadTeleOp.java](onbotjava/GamepadTeleOp.java) mevcut dosyanın yerini alır. Daha yeni yerel değişiklikler varsa önce farkları inceleyin.

`LlKameraTest` ham kamera verilerini gösterir. `LlTest`, `LlKonum` ve `LlOlcum` ilk prototipe aittir. V2 bunlara bağlı değildir.

## Kullanım ve sınırlar

**Deneysel sürüm.** Her TeleOp başlangıcında LL OTO etkin olur ve Pinpoint'e yazabilir. L3 + R3 ile LL İZLE ve LL OTO arasında geçiş yapılır. İZLE sonraki yazmaları durdurur. Önceki düzeltmeleri geri almaz.

Kamera adı `limelight`, pipeline 0, AprilTag 36h11, 82,55 mm ve 3D hedefleme kullanılır. Lensin merkez hattında, 150 mm önde ve zeminden 150 mm yüksekte olduğu varsayılır. Başlangıç konumu hâlâ gereklidir. Kamera eğimi iki ayrı duruşta Pinpoint verisiyle tahmin edilir. Büyük düzeltmeler ve yön güncellemesi için iki HIVE'ın tutarlı ölçümleri gerekir. HIVE geometrisi ve montaj varsayımları gerçek sahada doğrulanmalıdır.

## Doğrulama

Kaynaklar FTC SDK 12.0 ve Android API 34 ile yerel olarak derlendi. [BioSim](test/BioSim.java) yapay verilerle 1.200 kontrol çalıştırır. Bu test fiziksel kamera, Control Hub veya saha doğruluğunu ölçmez. Test dosyasını OnBot Java'ya yüklemek gerekmez.
