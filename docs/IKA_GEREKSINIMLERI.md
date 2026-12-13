# GÖKAY İHA — İKA Alt Sistemi Gereksinimleri (ARŞİVLENDİ / İPTAL EDİLDİ)

> [!CAUTION]
> **ARŞİVLENDİ / İPTAL EDİLDİ:**  
> [ADR-008](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/ARCHITECTURE_DECISIONS.md#L278-L307) ve güncel donanım BOM'u ([PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx)) doğrultusunda **8 kg İKA ve `WGM46-A` kepçe kilidi tasarımı iptal edilerek arşivlenmiştir**.  
> - Güncel modüler faydalı yük mimarisi (Gaz Tespiti, Zirai İlaçlama, Arazi Tohumlama, genişletilebilir YG Korozyon) için **[MODULER_SISTEM_MIMARISI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/MODULER_SISTEM_MIMARISI.md)** ve **[module_interface.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/module_interface.hpp)** belgelerine geçilmiştir.  
> - Native **C11 (`c/`) ve C++20 (`cpp/`) kod tabanında sıfır (`0`) adet `IKA`, `RELEASE_IKA` veya `WGM46` sembolü/yorumu bulunmaktadır** (CI tarafından otomatik doğrulanır).

---

## Arşivlenmiş Tarihsel Tasarım Notu

Aşağıdaki bölümler yalnızca eski Python prototipinin (`control/mission_fsm.py` içinde tarihsel referans olarak kalan eski yük bırakma kurgusu) neden terk edildiğini kayıt altına almak için salt-okunur arşiv olarak korunmaktadır; yeni C11/C++20 geliştirmelerinde **uygulanmaz**:

1. **Eski Kapsam:** `28 kg MTOW` ana taşıyıcı altında `8 kg 4x4 İKA` taşıma, `WGM46-A` servo mekanizması (`1100 PWM` kilitli / `1900 PWM` açık) ve `ika/` kara görevi iskeleti.
2. **Güncel Yerleşim:**
   - Eski `WGM46-A` kepçe kilidi yerine `gokay_safetyd` içinde genel **`PAYLOAD_ARM_INTERLOCK`** (varsayılan `LOW` röle/MOSFET/servo kesme) kullanılır ([SAFETY_C_DAEMON_DESIGN.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/SAFETY_C_DAEMON_DESIGN.md)).
   - Eski tek amaçlı `RELEASE_IKA` yerine `IModuleProfile` (`ModuleMode::None`, `Mode1` Gaz Tespiti, `Mode2` Zirai İlaçlama, `Mode3` Arazi Tohumlama ve genişletilebilir `profile_id >= 4`) kullanılır ([MODULER_SISTEM_MIMARISI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/MODULER_SISTEM_MIMARISI.md)).
   - Eski Python klasörlerinin iki aşamalı emeklilik planı için [NATIVE_GECIS_REHBERI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/NATIVE_GECIS_REHBERI.md) Bölüm 5.C ve [ADR-008](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/ARCHITECTURE_DECISIONS.md#L278-L307) geçerlidir.
