# LL Oto Kalibrasyon

Bu sürümde güncellenen dosyalar KameraIsik.java, KameraMontaj.java, LlOtoKalibrasyon.java ve LimelightKonum.java. Mevcut Okeanos maç projesiyle birlikte derle.

1. Limelight pipeline 0'da 3D AprilTag ölçümünü aç. Aynı hücrenin 30–33, 34–37, 38–41 veya 42–45 etiket grubundan iç veya dış simetrik çift görünmeli. Kamera hareket boyunca sabit olmalı.
2. Driver Station'da LL Oto Kalibrasyon seç. Robot hareketsizken INIT yap. Pinpoint hazır olduğunda START'a bas. Başlangıç noktası serbest.
3. D-pad aşağı ile alt sıra (905,3 mm), yukarı ile üst sıra (1267,7 mm) seçilir. Bunlar takımın tahmini ölçüleri. Sağ ve sol tuşlar değeri 5 mm değiştirir. Zeminden etiket merkezine ölçülen yüksekliği kullan. Bu referanstaki hata kamera yüksekliğine birebir eklenir.
4. İlk durakta otomatik pozlama taraması bitene kadar kolları bırak. Pipeline 0'ın diskteki pozlaması etrafında beş değer denenir. Her birinde etiket çiftinin görünme oranı ve derinlik kararlılığı puanlanır. X tekrar tarar. Tarama sonunda eski değer geri yüklenir. Bu özellik USB ID 0, 172.29.0.1:5807 ve sayısal exposure veya exposure_time alanı gerektirir.
5. Sol çubukla robot merkezli sür, sağ çubukla dön. Aynı hücreyi görerek 8–12 noktada dur. Titreşim bir ölçümün alındığını bildirir. Yakından uzağa, sağdan sola geç. Hedefi bazen görüntünün soluna, bazen sağına al. En az 40° yön farkı, 450 mm kamera derinliği ve 300 mm yatay dağılım gerekli. B son noktayı siler.
6. Y ile uygun montajı ve varsa başarılı pozlama seçimini kaydet. İki sonucu ekrandan ayrı kontrol et. RMS 30 mm veya en büyük hata 60 mm ve üzerindeyse montaj reddedilir. Kaydedilen ofsetler Pinpoint'in referans noktasına göredir. Yaw sola, pitch yukarı, roll ileri eksen çevresinde pozitif.
7. STOP sonrası Red veya Blue TeleOp'u yeniden INIT et. Kalibre mesajını kontrol et. Yeni montaj ODO + LL ve sadece LL yatay nişanında kullanılır. D-pad aşağı ile MegaTag konum düzeltmesi kameranın kendi saha haritası ve montaj ayarını kullanır.
