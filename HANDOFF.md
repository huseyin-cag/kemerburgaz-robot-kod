# Kemerburgaz FTC robotu · Yiğit için devir

## Kurulum ve ilk çalıştırma

1. Depoyu klonla, `main` dalını aç. Maçta kullanılan kaynaklar [onbotjava/](onbotjava/) altında. [FtcRobotController/](FtcRobotController/) Android Studio projesini, [limelight-v2/](limelight-v2/README.md) ise ayrı bir kamera denemesini içerir. Aynı isimli sınıflar çakıştığı için V2 klasörünü maç kaynaklarıyla birlikte OnBot Java'ya yükleme.
2. Windows'ta Python 3 ile [Robota Kod At.bat](Robota%20Kod%20At.bat) dosyasını aç. PC'yi Control Hub Wi-Fi ağına bağla. Wi-Fi üzerinden REV ve OnBot Java arayüzü `http://192.168.43.1:8080`, takımın PC Kontrol arayüzü `http://192.168.43.1:8091` adresindedir. İkinci portu kullanan modlarda `8092` de denenebilir.
3. Mevcut OnBot Java projesini ve Control Hub'daki `/sdcard/FIRST/pc_ayarlar.properties` dosyasını yedekle. Ardından **Degisenleri At + Derle** ile yükle ve sonucu kontrol et. İlk kurulumda tüm kaynakları gönder. Eski bir sınıfı kaynaktan sildiysen, robottaki kopyasını OnBot Java dosya listesinden kontrol et.
4. Driver Station'da doğru ittifakın `Red TeleOp` veya `Blue TeleOp` modunu seç. [Başlangıç çizimlerini](saha/baslangic-konumlari.svg) kullan. Son üç dakika içinde uygun otonom çalıştıysa TeleOp otonomun son pozunu kullanabilir. INIT telemetrisinde aynı mod ve beklenen başlangıç konumunu doğrula.

## Hangi dosya neyi yönetiyor?

| Konu | Dosya ve izlenecek yol |
| --- | --- |
| TeleOp | [GamepadTeleOp.java](onbotjava/GamepadTeleOp.java) kumanda ve kamera girişlerini okur. [RobotCekirdek.java](onbotjava/RobotCekirdek.java) sürüş, hedefe gitme, beklemede konum tutma ve atış izinlerini yönetir. |
| Şase ve odometri | [Sase.java](onbotjava/Sase.java) mecanum sürüşü, Pinpoint, teker güç rampası ve otonom akım korumasını içerir. [Saha.java](onbotjava/Saha.java) saha koordinatlarını ve ittifak dönüşümlerini tanımlar. |
| Atış ve besleme | [Atici.java](onbotjava/Atici.java) shooter RPM kontrolü, hedef RPM seçimi, feeder ve top sayımı. [AtisTablosu.java](onbotjava/AtisTablosu.java) balistik hesap, [AtisNoktaTesti.java](onbotjava/AtisNoktaTesti.java) saha ölçümü. |
| Flower | [FlowerMek.java](onbotjava/FlowerMek.java) servo ve çalışma sınırları. Otonom adımlarını ve hizalama koşullarını [OtonomTemel.java](onbotjava/OtonomTemel.java) yürütür. |
| Rota ve kalıcı ayarlar | [PcKontrol.java](onbotjava/PcKontrol.java) gömülü varsayılan rotaları ve robota kaydedilen ayarları yönetir. [otonom-planlayici.html](otonom-planlayici.html) rota çizimi, tahmini süre ve rota metni içindir. |
| Limelight | [LimelightKonum.java](onbotjava/LimelightKonum.java) TeleOp konum düzeltmesi, [LlKameraTest.java](onbotjava/LlKameraTest.java) saha kalibrasyonu telemetrisi. |
| Kayıt ve ayar | [MacKaydi.java](onbotjava/MacKaydi.java), [AkimKaydi.java](onbotjava/AkimKaydi.java), [mac-analiz.html](mac-analiz.html). Shooter ve şase otomatik ayarları `Oto Ayar - Shooter PID` ve `Oto Ayar - Sase PID` modlarında. |

## Maç kumandası

| Xbox / PlayStation | İşlev |
| --- | --- |
| Sol çubuk / sağ çubuğun X ekseni | Öteleme / dönüş |
| RB / R1 | Shooter aç veya kapat |
| LT / L2 | Shooter açıkken hedefleme ve atış. Çubuk komutu hedef noktaya otomatik gitmeyi keser. |
| LB / L1 | Intake aç veya kapat |
| RT / R2 | Sıkışan topu çıkarmak için mekanizmaları ters döndür |
| X / Kare | Basılıyken feederı elle çalıştırır, RPM kontrolünü beklemez |
| B / Daire | Flower aç veya kapat |
| D-pad sağ ve sol | Flower servo ofsetini 5° artır veya azalt |
| D-pad yukarı | Her maç modu yalnızca odometriyle açılır. TeleOp veya otonom INIT sırasında LL desteğini açıp kapatır. TeleOp sürüşünde de kullanılabilir. |
| D-pad aşağı | LL açıkken robot dururken geçerli Limelight ölçümüyle X, Y ve açıyı güncelle |
| Back / Share | Saha merkezli normal sürüş ve robot merkezli tam manuel mod arasında geçiş. Tam manuel modda shooter hedefi 2900 RPM. |
| Y–A / Üçgen–Çarpı | Atış noktası testi etkinse test hedefini 50 RPM artır veya azalt |

## Atış, sürüş ve maç kayıtları

- Otomatik feeder ilk atışta RPM, nişan ve konum onayı bekler. Seri sırasında top başına bekleme yoktur. Nişan veya bölge izni kaybolursa seri durur ve yeniden başlamak için RPM de doğrulanır. 70 RPM düşüş ve 35 RPM toparlanma yalnızca top sayımı içindir. Ayrı dipler oluşmazsa sayaç eksik sayabilir. Otomatik sıkışma kurtarması kapalıdır. Elle ters komutu çalışır. X ile elle besleme önceki gibi nişan ve hız iznini atlar.
- Geçerli bölge, açıklık ve duvar payı varsa TeleOp yerinden nişan alır. TeleOp ve atışa giden otonom duraklar son 350 mm içinde dönüşü canlı nişana bırakır. Geçerli pencere varsa normal varış için 40 mm, 80 mm/sn altında hız, 10 derece/sn altında dönüş ve 80 ms kararlılık aranır. Gevşek varışta mevcut konum sınırının iki katında 150 ms kuralı uygulanır. Yol tamamlanmadan otomatik besleme başlamaz.
- TeleOp ve otonomda HucreNisan beşgenin izdüşümünden top yarıçapını ve hata paylarını çıkarır. NisanKontrol sağ ve sol açısal payların %70’ini kullanır. Kamera hedefi gördüğünde üç kare onayı gerekir. Kilit noktasında pencere bulunamazsa aynı hücre için en çok 350 mm uzakta, açı payı her iki yönde en az 1,5° olan bir konum aranır. TeleOp tetik başına, otonom atış adımı başına bir düzeltme dener. Arama duvarı ve flower boyunu dikkate alır. Hareketli engel algılaması yoktur. İki sensörün izin verdiği yönler kesişmezse besleme bekler. Model ve hız eşikleri saha testinde doğrulanmalı.
- İtilme sırasında kilit eski konuma dönmeye devam eder. Kilitli atışta 80 mm/sn ve üzerindeki hızlar için uçuş süresi ve şase hızından yanal ve dik kayma tahmin edilir. Hız 40 mm/sn altına inince normal hesaba dönülür. Hareketli besleme için hız en çok 300 mm/sn, ivme en çok 2000 mm/sn², dönüş hızı 10 derece/sn altında ve RPM farkı en fazla %2,5 olmalı. Açıklık, kamera ve bölge denetimleri de geçerli olmalı. Hızın %15’i kadar ek belirsizlik ve 80 ms beslemeden çıkışa gecikme birer başlangıç varsayımıdır. Önce düşük hızda isabeti ve çıkış gecikmesini ölçün.
- Gamepad TeleOp CSV kaydında LT_BASILDI, YAKLASMA_BITTI, NISAN_ONAY ve ATES_BASLADI olaylarını karşılaştır. Yaklaşma iptali de yaklaşmanın sonudur. Nişan onayı varıştan önce gelebilir. Ek sütunlarda açı sınırları, kamera hatası, nişan ve feeder durumu bulunur. Gerçek komutu feeder_guc sütunundan, TeleOp hızını nisan_hiz_mm_sn sütunundan takip edin. Otonomda TeleOp’a özel alanlar kullanılmaz.
- Otomatik PID ayarları yalnızca ilgili OpMode çalıştırıldığında test edilir. Shooter ayarındaki fren denemesi başlangıç hızından 70 RPM düşüş hedefler. Filtreli ölçümde oluşan gerçek düşüş ve toparlanma süresi oto_ayar_shooter.txt dosyasına eklenir. Toparlanma bandı en fazla ±35 RPM olur. Bu ayar maçtaki feeder zamanlamasından bağımsızdır.
- Saha atış testi sırasında her noktada gerçek ve hedef RPM'i, mesafeyi ve atış sonucunu kaydet. Etkin ölçüm tablosunu PC Kontrol'den kontrol et. Mesafe iki ölçüm arasındaysa lineer interpolasyon uygulanır. Kalibrasyon ve rota ayarları Hub üzerinde saklandığı için yarışma öncesi kullanılan `pc_ayarlar.properties` dosyasını ayrıca yedekle.
- Shooter için 6 A yazılım sınırı kaldırıldı. Hub üzerindeki eski shooterAkimSiniri ayarı bu sürümde okunmaz. AkimKaydi.java notlarında 20 A ana sigortanın iki kez attığı belirtiliyor. Saha testinde önce shooter kalkışını tek başına, sonra şase ile birlikte akım ve voltaj kaydından kontrol edin.
- Yalnızca Expansion Hub port 1, shooter2 kullanılır. Eski CSV biçimindeki ikinci motor alanları sıfırdır. Shooter devri şase rampasını değiştirmez.
- Oto Ayar - Şase içinde MESAFE seçiliyse odoFren de aranır. TeleOp ve otonom kaydedilen aynı değeri kullanır. Otonom için önceki sabit 700 kaldırıldı.
- Kamera uyuşmazlığında üç ayrı çok etiketli kare doğrulanır. Açı düzeltmesi geçicidir. Uyuşmazlık dururken yarım saniye sürerse uygun durumda bir yeni bakış denenir. TeleOp tekrar doğrulayamazsa LT bırakılıp yeniden basılmalıdır.
- Elle sürüşte dört teker aynı yönde kendi komutunu sürdürüyorsa, her birinde en az %15 komut varsa ve Pinpoint hızı 80 mm/sn üstündeyse ek toplam rampa düşük yükte devreden çıkar. Bunun için her iki Hub akım ölçümü en çok 150 ms eski, toplam 0 ile 13,6 A arasında ve akım koruması kısma yapmıyor olmalı. Bunlar ilk saha testi için seçilen eşiklerdir. Teker başına rampa, fren, nişan ve otonom sınırları korunur.
- Şase ani güç artışlarını teker rampasıyla sınırlar. TeleOp ve otonomda süzülmüş toplam akım için koruma eşiği 17 A'dır. TeleOp'ta çubuklar bırakıldığında konum ve açı tutma devreye girebilir. Şase, shooter ve intake'i birlikte test ederken akım kaydını izleyin.
- Yükleyicide **Robottan Kayitlari Indir**, ardından [maç analizinde](mac-analiz.html) ilgili CSV'yi aç. Eksik veya çift sayımda `rpm1`, `rpm2`, `hedef1`, `hedef2`, `besliyor` ve `top` sütunlarını aynı zaman aralığında incele. Yanlış hedefleme şüphesinde `x_mm`, `y_mm` ve `aci_derece`yi voltaj ve akımla birlikte karşılaştır.

## Limelight saha kalibrasyonu

1. Control Hub donanım adını `limelight` olarak ayarla. Kod, yalnızca tek bir Limelight kayıtlıysa farklı bir adı da kabul eder. Limelight'ta Pipeline 0, Full 3D, doğru BIOBUZZ saha haritası ve ölçülen kamera montaj ofsetlerini kullan.
2. Driver Station'da **LL Kamera Test → INIT** aç. Robotu bilinen saha koordinatına ve açıya yerleştir. `Saha pozu` satırında X/Y/Z, açı ve tag sayısını kontrol et. Saha merkezi orijin, +X Blue duvarı ve +Y seyirciden uzağa. İşaret ve açı hatalarını yakalamak için iki yarıda ve farklı açılarda test et.
3. Blue veya Red TeleOp'ta D-pad yukarı ile LL açıldıktan sonra robot dururken **D-pad aşağı** ile aynı ölçümü Pinpoint'e yaz. Telemetri sonucunu kontrol et. Kod hazır Pinpoint, geçerli Pipeline 0 karesi, en az bir tag ve en fazla 140 ms kare yaşı ister. Tag görünür görünmez kendiliğinden konum yazımı yapılmaz.

## Otonom ve teslim sonrası saha kontrolü

- Otonom 1 ve 2, PC Kontrol'deki ilgili rota yuvalarını kullanır. Planlayıcıdan rota metnini dışarı al ve yön, başlangıç, duraklar ve parkı iki ittifakta doğrula. Hub'da kaydedilmiş özel rota varsa gömülü varsayılandan farklı olabilir. Özellikle Chrome'da düzenlenen son park noktasının aktif planla eşleştiğini teyit et.
- Önce **Otonom 1/2 Sürüş** varyantıyla yolu ve Flower giriş/çıkış doğrultusunu kontrol et. Ardından tam rotada atış sayısını, Flower hareketini ve park dahil gerçek bitiş zamanını CSV ile doğrula. Planlayıcının gösterdiği süre tahmindir, 30 saniye sınırı için saha ölçümünü kullan.
- İlk tam saha denemesinde iki yarıda atış, en az bir ardışık besleme serisi, beklemede şase tutuşu ve Limelight konum güncellemesini kaydet. Bu teslimde OnBot Java kaynakları yerelde derlendi. Robot üzerinde yükleme ve saha doğrulaması yapılmadı.
- Bir sonraki kod değişikliğine `git pull --ff-only` ile başla. Saha ayarı veya rota değiştiğinde kullanılan plan metninin ve ayarların bir kopyasını ekip içinde sakla. Yerel yükleme durumu ve maç kayıtları `.gitignore` kapsamındadır.
