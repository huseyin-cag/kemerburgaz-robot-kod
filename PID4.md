# 4 Top - Kesintisiz PID

Bu paket Kemerburgaz maç kodunun 37dbae5 sürümüne dayanır. Hub'daki kaynakları yedekle. Aynı sürüm kuruluysa OnBot Java'da org.firstinspires.ftc.teamcode altında Atici.java dosyasını güncelle ve DortTopTesti.java dosyasını ekle. Build Everything ile derle. Atici.Volan içinde yalnızca filtre öncesi RPM saklanır. Hub'da farklı bir Atici sürümü varsa yerel değişiklikleri koru.

Tam kurulum için robotun Wi-Fi ağına bağlan. Windows'ta Robota Kod At.bat, macOS'ta proje klasöründen python3 robota-kod-at.py çalıştır. Yeni klasörde yükleyici tüm onbotjava kaynaklarını gönderebilir.

1. Atış alanını boşalt ve robotu sabitle. Dört topu hazırla. Driver Station'da 4 Top - Kesintisiz PID → INIT → START seç.
2. RB/R1'e bir kez bas. İlk örnek bu anda alınır. Hız 2900 RPM civarında sabitlenince X/Kare tuşunu basılı tut. Feeder ve intake PC Kontrol'deki başlangıç güçleriyle kesintisiz çalışır. Hız, nişan, top sayısı veya sıkışma kontrolü beslemeyi kesmez.
3. Dördüncü top çıkınca X'i bırak. Besleme durur. Volan 3 saniye daha hedefi tutar ve otomatik kapanır. BITTI mesajından sonra STOP'a bas. Erken sonlandırmak için B/Daire veya STOP. Süre sınırı RB'den itibaren 30 saniye. Yeni seri için tekrar INIT yap.
4. Yükleyicide Robottan Kayitlari Indir seç. pid4.html içinde mac_kayitlari/PID4_….csv aç. Dosya Hub'da /sdcard/FIRST/mac_kayitlari/ altında saklanır. Test tamamlanana kadar .part uzantılıdır.
5. Dipleri gözle kontrol et. Gerekirse grafiğe tıklayarak işaretleri düzelt. İlk dönüş ve yerleşme dipten ölçülür. 250 ms ile kıyaslarken maç beklemesinin dipten önce, düşüş algılandığında başladığını hesaba kat. İlk üç ölçüm sonraki topla kesilebilir. Son toparlanmayı ayrıca incele.

CSV'de dt_ms ölçümler arası süre, ilk örnekte 0. PID hesabı ilk örnekte 20 ms, devamında 1–100 ms aralığına sınırlanmış süre kullanır. raw SDK hızından çevrilen RPM, rpm filtreli değer, p/i/d/f voltaj düzeltmesi öncesi katkılar, power son gönderilen güç, limited önceki kayıtlarla uyumluluk için saklanan akım sınırlama bayrağıdır. Shooter akım sınırı kaldırılan sürümde bu sütun 0 kalır. Voltaj yaklaşık 250 ms aralıkla güncellenir. Hesaplanan aşım PID'nin tek başına sebep olduğunu kanıtlamaz.
