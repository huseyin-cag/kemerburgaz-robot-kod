# LL Rota - RED 30–33 ve 34–37

Antrenman için Driver Station'ın TeleOp listesinden seç. Önceki LL Oto Kalibrasyon sürümü kuruluysa LlSahaPoz.java, LlRota.java ve LlRotaUst.java eklenir.

## Sol üst köşeden otomatik başlangıç

TeleOp listesinden **LL RED Kose - Loading Zone** seç. Bu mod için LlRota.java ve LlRedKose.java birlikte güncellenir. Şasenin arkasını üst duvara, robotun kendi sağ yanını kırmızı duvara yasla. Intake, kamera ve atış yönü görselde aşağıya, kırmızı Loading Zone yönüne bakar. Başlangıç X −1606,3 mm, Y +1600,3 mm, açı −90°.

INIT ve START sonrası alanı boşaltıp A tuşuna bas. Robot dönmeden önce sağ aşağıya (−1250, 1240), ardından sağa (−780, 1240) gider. İlk ölçümü (−304,8, 1400) konumunda 30–33 etiketleriyle alır. 16 durak sonunda ilk ölçüm noktasında durur. B veya çubuk hareketi rotayı iptal eder. Engel algılama yoktur.

## HIVE karşısından doğrudan başlangıç

Kırmızı HIVE'ın seçtiğin yüzüne dik bak. Robotun X koordinatı iki modda da −304,8 mm.

| TeleOp | Başlangıç Y | Ön yön | Açı |
|---|---|---|---|
| LL Rota - RED 30-33 | +1400 mm | −Y | −90° |
| LL Rota - RED 34-37 | −1400 mm | +Y | +90° |

 457 mm uzunluğundaki şasenin arka kenarı ile seyirci tarafındaki duvar arasında 200,3 mm kalır. Merkez, saha orta ekseninin 304,8 mm kırmızı tarafında. Robotun çevresinde başlangıçtan sağa ve sola 1,2 m, öne 0,9 m boşluk bırak. Flower kapalı olmalı. Rota engel algılamaz.

1. Pipeline 0'da AprilTag 3D ölçümü açık olmalı. Önce INIT yap ve sabit bekle.
2. START ile Pinpoint başlangıcı yazılır. A / Çarpı ile otomatik rota başlar. B / Daire, sürüş çubukları veya STOP ile iptal et.
3. Her durakta 450 ms sabitlenme ardından 21 farklı kare alınır. Seçilen yüzdeki etiketlerin dördü de görünmeli. Sensör kaybı, 1,5 saniye ilerleme olmaması veya bir durağın 12 saniyeyi aşması rotayı durdurur.
4. İlk 12 durak montaj hesabını besler. Son dört durakta kamera ile hesaplanan saha pozunu Pinpoint ile karşılaştırır. Dört kontrolde en büyük hata 60 mm ve 3° içinde, montaj RMS hatası 30 mm altında ve en büyük montaj hatası 60 mm altındaysa Y ile kaydet. Kaydetmek TeleOp nişan ofsetlerini günceller.
5. Robottan Kayitlari Indir ile mac_kayitlari klasöründe LLRota_*.csv ham kayıtlarını ve başarılı montaj çözümünden sonra oluşan *_poz.csv raporunu aç. validation=1 bağımsız kontrol durağıdır. Ham veride h_rad radyan, kamera vektörleri sağ, aşağı, ileri mm. Poz raporunda açılar derece, konumlar mm.

Saha modeli takımın BioPoz hesabındaki yaklaşık etiket merkezi X −323,85, Y ±331,3, Z 1267,7 mm değerlerini kullanır. Ölçülen hata Pinpoint'e göredir. Pozlama taraması eski LL Oto Kalibrasyon modunda kalır.
