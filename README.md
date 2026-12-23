# Salamandra anfibia · Webots e PPO

Una salamandra robotica percorre un tratto di sabbia, scende lungo una rampa ed entra in acqua. Durante l'immersione cambia l'ondulazione del tronco e ripiega le zampe per passare al nuoto.

Il **Central Pattern Generator (CPG)** genera il ritmo della locomozione. Una politica **Proximal Policy Optimization (PPO)** osserva il robot e corregge frequenza, ampiezza del tronco, sterzo e ampiezza delle zampe. Il modello addestrato è incluso. La demo usa la CPU.

### Demo v1.3

Il robot parte con la stessa direzione nominale di 90° usata negli esperimenti. Dopo otto campioni, un regolatore proporzionale filtrato corregge il comando di sterzo di PPO4 in base allo scarto laterale del centro di massa. L’intervento termina al passaggio al nuoto. I pesi PPO4 sono invariati. Il [confronto dei due regolatori](docs/esperimenti.md#demo-v13) riguarda la demo ed è distinto dalla validazione V17.3.

## Avvio rapido su Windows

1. Installa [Webots](https://cyberbotics.com/) e [Python 3.12 a 64 bit](https://www.python.org/downloads/). La configurazione di riferimento è Windows 11, Webots R2027a e Python 3.12.10. Rendi Python disponibile nel PATH oppure installa il launcher `py`.
2. Clona il repository oppure estrai tutto lo ZIP in una cartella scrivibile. Lascia compressi i due modelli in `models/`.
3. Esegui **install.cmd** una volta. Crea l'ambiente locale `.venv`, installa PyTorch per CPU e le dipendenze, poi verifica una predizione. Per l'installazione e il primo caricamento degli sfondi Webots serve una connessione Internet.
4. Chiudi eventuali altre simulazioni della salamandra. Esegui **demo.cmd**. Se il mondo non si apre automaticamente, apri [worlds/salamandra.wbt](worlds/salamandra.wbt) da Webots con **File → Open World**.
5. In Webots premi **Play a 1×**. Quando nella console di Webots compare **TCP 5009**, torna al terminale e premi **Invio**. Hai quattro secondi per tornare alla finestra della simulazione.

Il terminale mostra il tempo simulato, i metri percorsi lungo Y e la percentuale di transizione del tronco. L'episodio termina con esito positivo se il robot raggiunge la soglia di arresto prima della parete finale, a Y = 5,20 m. Il programma indica anche eventuali altri motivi di arresto. Per ripetere chiudi il mondo e riavvia la demo.

### Avvio da PowerShell

Dalla cartella che contiene questo README, in alternativa al doppio clic, esegui una riga alla volta.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --index-url https://download.pytorch.org/whl/cpu torch==2.15.0
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe demo.py --check
.\.venv\Scripts\python.exe demo.py
```

Per collegarti a un mondo già aperto usa `demo.cmd --manual` da Prompt dei comandi oppure `.\demo.cmd --manual` da PowerShell.

### Linux con Python 3.12

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install --index-url https://download.pytorch.org/whl/cpu torch==2.15.0
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python demo.py --check
.venv/bin/python demo.py
```

Se Webots non è nel PATH, apri il mondo manualmente e usa `.venv/bin/python demo.py --manual`.

## Quale file usare

| Obiettivo | File | Funzione |
|---|---|---|
| Vedere la simulazione | [demo.py](demo.py) | Esegue PPO4 nel [mondo definitivo](worlds/salamandra.wbt) con la rampa originale a circa 8°, pareti verdi, una sola isola e maglie da 25 cm. |
| Capire il controllo | [controllers/iniziale_ppo](controllers/iniziale_ppo/iniziale_ppo.py) | Webots avvia il Supervisor che legge i sensori, aggiorna il CPG e comanda i motori. |
| Esaminare i dati | [docs/esperimenti.md](docs/esperimenti.md) | Spiega i log, la validazione e i limiti del confronto. |
| Ripetere le prove | [evaluate.py](evaluate.py) | Confronta quattro configurazioni sul [mondo sperimentale](worlds/esperimenti.wbt). |
| Ripetere la fase finale di addestramento | [train.py](train.py) | Trasferisce la politica PPO3 a quattro azioni e prosegue l'addestramento. |
| Controllare i file | [tests/test_demo.py](tests/test_demo.py) | Verifica scena, sequenza sperimentale e scambio di messaggi con un server simulato. |

I nuovi CSV e checkpoint finiscono in `runs/`, esclusa da Git. Le prove storiche in `docs/` rimangono inalterate. Le cartelle `worlds/` e `controllers/` devono restare affiancate.

## Se la simulazione non parte

| Sintomo | Cosa controllare |
|---|---|
| Windows segnala WinError 1155 | Apri manualmente il mondo indicato dal terminale. Per installazioni personalizzate imposta `WEBOTS_HOME` sulla cartella di Webots contenente `msys64` prima di avviare la demo. |
| Webots segnala che Python non è disponibile | In **Tools → Preferences → General → Python command** seleziona il percorso completo di Python 3.12. Ricarica il mondo. |
| Errore sul modulo `controller` | Avvia il Supervisor tramite Webots. Il terminale esegue soltanto il client. Il modulo è fornito da Webots. |
| Connessione rifiutata oppure porta occupata | Tieni aperto un solo mondo. Ricaricalo, premi Play e attendi il messaggio TCP 5009 prima di proseguire. Il collegamento usa solo `127.0.0.1`. |
| Il robot attende | Il controller aspetta il client. Conferma con Invio nel terminale della demo. |
| Mancano sfondi o luci | Verifica la connessione alle risorse di Cyberbotics su GitHub e la versione di Webots. La griglia della sabbia è locale. |
| Checkpoint mancante | Ripristina entrambi i file ZIP originali in `models/`. Il programma controlla l'integrità dei file prima di caricarli. |

## Crediti

Progetto di **Mattia Munafò**. La scena deriva dal modello Salamandra Robotica EPFL BioRob distribuito con Webots. I crediti originali sono riportati nei mondi e nelle [note sulle risorse](NOTICE.md).
