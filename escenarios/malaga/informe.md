# Escenario `malaga`

## Red
- Aristas: 422
- Limites SUMO: x = [0.00, 868.71], y = [0.00, 1688.48]  (869 x 1688 m)
- Coches con ruta: 594 (uno cada 5 s, 30% car_ue)

## UAVs
- Number of UAVs: 3  (Relay Mode: si, total en SUMO: 6)
- Arista de insercion (`UAV Spawn Edge`): `1051302098`
- Bases (coordenadas SUMO):
  - base 0: (440.31, 840.31)  -> OMNeT (690, 1098); a 19.8 m del carril de coches mas cercano
  - base 1: (130.31, 130.31)  -> OMNeT (380, 1808); a 492.3 m del carril de coches mas cercano
  - base 2: (130.31, 1550.31)  -> OMNeT (380, 388); a 440.6 m del carril de coches mas cercano
  - base 3: (730.31, 290.31)  -> OMNeT (980, 1648); a 246.7 m del carril de coches mas cercano
  - base 4: (730.31, 1390.31)  -> OMNeT (980, 548); a 187.1 m del carril de coches mas cercano
  - base 5: (130.31, 550.31)  -> OMNeT (380, 1388); a 97.4 m del carril de coches mas cercano
  - base 6: (130.31, 1130.31)  -> OMNeT (380, 808); a 52.0 m del carril de coches mas cercano
  - base 7: (730.31, 640.31)  -> OMNeT (980, 1298); a 79.6 m del carril de coches mas cercano
  - base 8: (730.31, 1030.31)  -> OMNeT (980, 908); a 20.6 m del carril de coches mas cercano
  - base 9: (400.31, 350.31)  -> OMNeT (650, 1588); a 144.5 m del carril de coches mas cercano

## config.json (copiar a mano estas claves, ver `config_fragmento.json`)
- "Network file": "../escenarios/malaga/malaga.net.xml"
- "Sumocfg file": "../escenarios/malaga/malaga.sumocfg"
- "xmin": 0.0
- "xmax": 868.71
- "ymin": 0.0
- "ymax": 1688.48
- "UAV Spawn Edge": "1051302098"
- "uav_data": solo cambia el primer punto (la base) de cada UAV, ver arriba

## OMNeT++ (`mapa.ini`)
- playgroundSizeX/Y = 1370 m / 2190 m (red + 2 x margen 250)
- Espera de gNodeB: initialX = 1570 m
- numGnb = 6
- Centro del mapa en coordenadas OMNeT++: (684, 1094)

## Gemelo digital
- El mapa ocupa x = [250, 1119], y = [250, 1938] en coordenadas OMNeT++.
- `AREA_SIZE_X/Y` de los `digital_twin_*.py`: 1370 / 2190 para cubrirlo entero (ahora estan puestos al tamano de Madrid sin margen: 1410 / 1212).

## Validacion en SUMO
- Plugin sin cambios: NO funciona: edges[20] = '-191988976#3' -> Vehicle 'uav_legacy' is not allowed to depart on any lane of edge '-191988976#3'.
- coches_insertados: 362 (Loaded: 594)
- coches_en_red_al_final: 253
- coches_parados_>300s_al_final: 244
- maximo_parados_>300s: 242
- pendientes_de_insertar: 228
- colisiones_entre_coches: 0
- AVISO: 244 coches llevan mas de 300 s parados al final: hay un atasco que con time-to-teleport=-1 no se deshace. Prueba con mas --periodo (menos coches) o con --teleport 300
- AVISO: Muchos coches no consiguen entrar en la red: demasiada demanda
