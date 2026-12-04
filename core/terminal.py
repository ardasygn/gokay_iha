"""
GÖKAY İHA TAKIMI - Terminal Kodlama (CP1254 / UTF-8) Güvenlik Yardımcıları

Windows Türkçe (CP1254) varsayılan terminallerinde Unicode karakterlerin
`UnicodeEncodeError` oluşturmasını önler; gerçek konsol akışlarını UTF-8'e
veya hata toleranslı moda geçirir (testlerdeki `io.StringIO` yönlendirmelerine dokunmaz).
"""

import io
import sys


def ensure_utf8_stdio() -> str:
    """
    `sys.stdout` ve `sys.stderr` gerçek `io.TextIOWrapper` ise UTF-8 + replace
    hata işleme moduna ayarlar. Aktif stdout kodlama adını döndürür.
    """
    for stream_name in ("stdout", "stderr"):
        stream = getattr(sys, stream_name, None)
        if not isinstance(stream, io.TextIOWrapper):
            continue
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            try:
                stream.reconfigure(errors="replace")
            except Exception:
                pass
    return str(getattr(sys.stdout, "encoding", "utf-8") or "utf-8")
