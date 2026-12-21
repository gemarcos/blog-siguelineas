PANEL DEL ROBOT SIGUELINEAS

1. Necesitas Python 3 (Windows: python.org o Microsoft Store; Linux y Mac ya lo traen).
2. Abre el panel:
     Linux / Mac:  python3 panel.py
     Windows:      doble clic en panel.py
3. Se abre en el navegador. La primera vez pregunta vuestro numero de equipo.
   Para cambiarlo, pulsa el nombre arriba a la izquierda.
4. Movil en la misma WiFi que el ordenador: "Abrir en el movil" y escanea el QR.

PANEL DIRECTAMENTE EN EL MOVIL (con datos, sin ordenador)
  Android: instala "Pydroid 3" (Play Store), copia panel.py y panel.html al
           movil en la misma carpeta, abre panel.py en Pydroid y pulsa Play.
           Luego abre Chrome en  localhost:8013
  iPhone:  instala "a-Shell" (App Store), copia los dos archivos a su carpeta,
           escribe  python3 panel.py  y abre Safari en  localhost:8013

Funciona con cualquier robot que publique los mensajes del enunciado: cronometra
cada vuelta, comprueba distancia, PING y mensajes, y la guarda en
vueltas_equipoN.csv (se abre con Excel).

Ver el robot en vivo (sensores, motores, distancia) es opcional. Tu ESP32 tiene
que publicar, unas 5 veces por segundo, en el topic SETR-panel/2026/N:
    {"t":[izq,centro,der,cm,motorIzq,motorDer],"st":"F"}
  izq/centro/der: 0 (blanco) a 100 (negro)    cm: 255 si no hay nada
  motores: -255 a 255    st: W espera, F sigue, S busca, B frena, E parado
Y al empezar, si quieres guardar la configuracion con cada vuelta:
    {"cfg":[velocidadRecta,velocidadMinima,KP,KD]}

Probar sin robot:  python3 panel.py --demo
Windows puede preguntar por el cortafuegos: acepta para poder verlo en el movil.
