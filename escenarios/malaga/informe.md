# Escenario `malaga`

## Red
- Aristas: 2954
- Limites SUMO: x = [0.00, 2211.49], y = [0.00, 1688.48]  (2211 x 1688 m)
- Coches con ruta: 800 (uno cada 4.5 s, calculado, 30% car_ue)

## UAVs
- Number of UAVs: 3  (Relay Mode: si, total en SUMO: 6)
- Arista de insercion (`UAV Spawn Edge`): `-529732518#1`
- Bases (coordenadas SUMO):
  - base 0: (1113.27, 873.27)  -> OMNeT (1363, 1065); a 15.5 m del carril de coches mas cercano
  - base 1: (253.27, 253.27)  -> OMNeT (503, 1685); a 56.5 m del carril de coches mas cercano
  - base 2: (1953.27, 253.27)  -> OMNeT (2203, 1685); a 318.9 m del carril de coches mas cercano
  - base 3: (253.27, 1433.27)  -> OMNeT (503, 505); a 102.0 m del carril de coches mas cercano
  - base 4: (1953.27, 1433.27)  -> OMNeT (2203, 505); a 68.5 m del carril de coches mas cercano
  - base 5: (913.27, 253.27)  -> OMNeT (1163, 1685); a 57.1 m del carril de coches mas cercano
  - base 6: (483.27, 853.27)  -> OMNeT (733, 1085); a 16.9 m del carril de coches mas cercano
  - base 7: (1733.27, 843.27)  -> OMNeT (1983, 1095); a 17.2 m del carril de coches mas cercano
  - base 8: (863.27, 1433.27)  -> OMNeT (1113, 505); a 200.6 m del carril de coches mas cercano
  - base 9: (1413.27, 1333.27)  -> OMNeT (1663, 605); a 15.3 m del carril de coches mas cercano

## config.json (copiar a mano estas claves, ver `config_fragmento.json`)
- "Network file": "../escenarios/malaga/malaga.net.xml"
- "Sumocfg file": "../escenarios/malaga/malaga.sumocfg"
- "xmin": 0.0
- "xmax": 2211.49
- "ymin": 0.0
- "ymax": 1688.48
- "UAV Spawn Edge": "-529732518#1"
- "uav_data": solo cambia el primer punto (la base) de cada UAV, ver arriba

## OMNeT++ (`mapa.ini`)
- playgroundSizeX/Y = 2720 m / 2190 m (red + 2 x margen 250)
- Espera de gNodeB: initialX = 2920 m
- numGnb = 6
- Centro del mapa en coordenadas OMNeT++: (1356, 1094)

## Gemelo digital
- El mapa ocupa x = [250, 2461], y = [250, 1938] en coordenadas OMNeT++.
- `AREA_SIZE_X/Y` de los `digital_twin_*.py`: 2720 / 2190 para cubrirlo entero (ahora estan puestos al tamano de Madrid sin margen: 1410 / 1212).

## Validacion en SUMO
- Plugin sin cambios: funciona: edges[20] = '-1185725461' admite el UAV (por casualidad: depende del orden de la red)
- coches_insertados: 798 (Loaded: 800)
- coches_en_red_al_final: 89
- coches_parados_>300s_al_final: 0
- maximo_parados_>300s: 3
- pendientes_de_insertar: 2
- colisiones_entre_coches: 0
- Todo correcto
