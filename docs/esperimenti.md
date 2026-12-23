# Controllo, esperimenti e dati

## Come si muove la salamandra

Webots integra la dinamica con un passo di 4 ms. Il Supervisor comanda sei giunti del tronco e quattro zampe. Ogni 0,20 s simulati, il client Python invia quattro correzioni normalizzate in [−1, 1]. La rete PPO4 riceve 24 osservazioni. I due strati nascosti della politica hanno 64 unità ciascuno.

| Comando | Effetto sul CPG |
|---|---|
| Frequenza | Correzione fino a ±0,10 Hz |
| Ampiezza del tronco | Correzione fino a ±0,03 rad |
| Sterzo | Contributo fino a ±0,025 rad, con limite di ±0,030 rad sul comando combinato |
| Ampiezza delle zampe | Obiettivo terrestre di 0,45 ± 0,05 rad |

Il controller interpola i comandi e gestisce la transizione in funzione dell'immersione. Il ripiegamento degli arti anteriori e posteriori è tracciato separatamente. La politica opera sopra questa logica. Durante la demo la predizione è deterministica e i pesi rimangono fissi.

## Come leggere la demo

Il file `runs/demo_*.csv` registra una riga per azione. `t_s` è il tempo simulato. `avanzamento_m` indica la variazione della posizione Y del nodo principale dalla partenza. `scarto_com_m` è lo spostamento laterale del centro di massa. I contatti anteriori e posteriori sono conteggi di punti, non misure di forza. `blend` descrive la transizione del tronco. `piega_ant` e `piega_post` descrivono il ripiegamento. Per l'esito leggi `successo` e `motivo` nell'ultima riga.

## Due scenari separati

- **Demo** · `worlds/salamandra.wbt` mantiene l'angolo del mondo iniziale di 0,1396 rad, pari a circa 7,9985° in discesa. Il Supervisor conserva la posa della rampa durante il reset. La grande isola è stata rimossa. Il rivestimento inferiore e la griglia sono visivi.
- **Esperimenti** · `worlds/esperimenti.wbt` riprende la V17.0 senza barra. Il Supervisor riposiziona la rampa secondo l'angolo richiesto a ogni episodio. Le pendenze di discesa sono riportate con segno negativo nei risultati.

## Validazione archiviata V17.3

I [48 episodi](episodi.csv) e il [riepilogo](riepilogo.csv) provengono dal confronto storico nel mondo sperimentale. Ogni combinazione è stata eseguita tre volte. Le colonne riportano quanti episodi hanno raggiunto il traguardo.

| Metodo | Discese 5°, 7° e 9° | Discesa 8° | Totale |
|---|---:|---:|---:|
| CPG | 7/9 | 2/3 | 9/12 |
| PPO3 | 7/9 | 3/3 | 10/12 |
| PPO4 | 9/9 | 2/3 | 11/12 |
| PPO4 con quarta azione azzerata | 4/9 | 3/3 | 7/12 |

Con PPO4 sulle pendenze intermedie lo scarto laterale assoluto medio del centro di massa è stato 3,60 cm. La durata media della transizione è stata 2,73 s. Il conteggio parte quando il blend del tronco raggiunge il 5% e termina quando tronco e arti raggiungono tutti il 95%. Raggiungere il nuoto e completare il percorso sono due esiti distinti.

Le repliche sono poche e usano una politica deterministica. In prove successive a 5° si è osservato anche un rallentamento iniziale. La causa non è stata isolata. I numeri storici descrivono gli episodi archiviati, senza garantire una replica identica nella demo.

## Comandi opzionali

Usa l'interprete dell'ambiente virtuale. Da PowerShell nella cartella del repository puoi eseguire questi controlli senza Webots.

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
.\.venv\Scripts\python.exe evaluate.py
.\.venv\Scripts\python.exe train.py
```

Per eseguire il **confronto**, apri `worlds/esperimenti.wbt`, premi Play e attendi TCP 5009. Poi esegui il comando seguente. Il piano include CPG con correzioni nulle, PPO3, PPO4 e PPO4_FISSO con la sola quarta azione azzerata. Usa i modelli distribuiti in `models/`.

```powershell
.\.venv\Scripts\python.exe evaluate.py --avvia
```

Per ripetere **l'ultima fase di addestramento**, ricarica il mondo sperimentale e premi nuovamente Play. Esegui separatamente il comando seguente.

```powershell
.\.venv\Scripts\python.exe train.py --avvia
```

Si parte da PPO3 a 28.672 passi. Il trasferimento dei pesi viene verificato su 128 osservazioni sintetiche. Con seed 171 si aggiungono 16.384 passi su discese a 4°, 6°, 8° e 10°, salvando un checkpoint ogni 4.096 passi. La demo usa il checkpoint originale a **12.288 passi aggiuntivi**. I nuovi modelli restano nella propria cartella in `runs/`. Il pacchetto parte da PPO3 preaddestrato e non ricostruisce le fasi precedenti da zero.

La funzione di ricompensa include avanzamento, scarto e velocità laterali, inclinazione, variazione delle prime tre azioni ed esito della transizione e dell'episodio. Per i coefficienti vedi [env_v95.py](../salamandra/env_v95.py).

## Demo v1.3

Il riferimento è l’asse +Y. Il reset conserva l’allineamento di base di V17 e rimuove i 3,4° aggiuntivi della v1.2. Lo scarto laterale è misurato rispetto al centro di massa alla partenza. Ogni 0,20 s, a partire da 1,60 s, si calcola la media con segno degli ultimi otto scarti in metri. Il contributo obiettivo è −2 volte la media, limitato a ±0,22. Il regolatore applica il 30% della differenza fra obiettivo e contributo precedente. Il risultato si somma alla terza azione PPO4 per il passo successivo, con saturazione a ±1. Quando il tronco e i due gruppi di arti raggiungono tutti il 95% della transizione, il contributo si azzera definitivamente. Il controller acquatico di base resta attivo.

### Confronto del 23 dicembre 2026

Nelle [dieci prove preliminari](confronto90.csv) in Webots a 7,9985° di discesa, entrambi i metodi partivano da 89,931°. Il test alternava l’ordine dei metodi tra repliche. Il riferimento a soglia usava la logica della v1.2 senza i 3,4° aggiuntivi. I dati sono stati raccolti con lo script di confronto prima dell’integrazione.

| Regolatore | Successi | Scarto assoluto medio del centro di massa a inizio transizione | Massimo scarto del nodo principale |
|---|---:|---:|---:|
| Soglia di 8 cm | 4/5 | 15,01 cm | 50,02 cm |
| Continuo | 5/5 | 6,31 cm | 42,08 cm |

L’inizio della transizione coincide con il primo campione al 5% o più del blend del tronco. La soglia di arresto laterale di 50 cm riguarda il nodo principale. Il margine minimo del regolatore continuo è stato 7,92 cm. Cinque repliche in un solo scenario non stabiliscono l’affidabilità generale o la superiorità rispetto alla demo v1.2 completa. I risultati riguardano il sistema integrato CPG, PPO4 e feedback.

## Archivio v1.2 · verifica del 23 dicembre 2026

La demo v1.2 applicava una correzione iniziale di +3,4° rispetto alla posa di riferimento. Nelle cinque prove la direzione misurata era di 93,33°. La correzione aggiuntiva dello sterzo considera la media con segno dello scarto laterale del centro di massa su otto azioni (1,6 s nominali). Si attiva a 8 cm in valore assoluto, si disattiva a 4 cm e filtra il contributo con coefficiente 0,30. La correzione è limitata a ±0,22 sul terzo comando normalizzato. Quando il blend del tronco e il ripiegamento di entrambi i gruppi di arti raggiungono il 95%, il contributo aggiuntivo viene azzerato per il resto dell'episodio.

Nel CSV della demo, `sterzo_ppo` è il comando proposto dalla rete, `delta_sterzo` la modifica applicata e `sterzo_norm` il comando inviato. Il limite di 50 cm riguarda lo scarto assoluto del nodo principale dalla sua posizione iniziale. Il picco del centro di massa si riferisce ai campioni registrati ogni 0,2 s.

Il [riepilogo delle cinque prove](demo_5_prove.csv) riporta i valori arrotondati del terminale dello script di prova prima dell'integrazione. Tutte le prove hanno raggiunto la parete di arrivo con arresto preventivo. Il tempo medio simulato è 59,20 s e il margine minimo è 18,15 cm. Lo sterzo aggiuntivo è intervenuto nelle prove 1 e 5. Una cella vuota indica assenza di interventi. Queste prove sono una verifica della configurazione della demo. Il campione ridotto e l'assenza di prove appaiate impediscono di isolare l'effetto del solo sterzo. Addestramento e confronto V17.3 conservano il protocollo originale.
