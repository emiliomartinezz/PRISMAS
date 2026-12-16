# Escenario `getafe`

## Red
- Aristas: 1219
- Limites SUMO: x = [0.00, 1558.90], y = [0.00, 1529.07]  (1559 x 1529 m)
- Coches con ruta: 514 (uno cada 7 s, calculado, 30% car_ue)

## UAVs
- Number of UAVs: 3  (Relay Mode: si, total en SUMO: 6)
- Arista de insercion (`UAV Spawn Edge`): `28747923`
- Bases (coordenadas SUMO):
  - base 0: (779.36, 769.36)  -> OMNeT (1029, 1010); a 15.1 m del carril de coches mas cercano
  - base 1: (229.36, 229.36)  -> OMNeT (479, 1550); a 34.7 m del carril de coches mas cercano
  - base 2: (1329.36, 229.36)  -> OMNeT (1579, 1550); a 24.7 m del carril de coches mas cercano
  - base 3: (229.36, 1299.36)  -> OMNeT (479, 480); a 189.6 m del carril de coches mas cercano
  - base 4: (1329.36, 1299.36)  -> OMNeT (1579, 480); a 292.4 m del carril de coches mas cercano
  - base 5: (239.36, 759.36)  -> OMNeT (489, 1020); a 55.7 m del carril de coches mas cercano
  - base 6: (1309.36, 759.36)  -> OMNeT (1559, 1020); a 60.4 m del carril de coches mas cercano
  - base 7: (769.36, 1299.36)  -> OMNeT (1019, 480); a 184.5 m del carril de coches mas cercano
  - base 8: (759.36, 229.36)  -> OMNeT (1009, 1550); a 19.6 m del carril de coches mas cercano
  - base 9: (1039.36, 489.36)  -> OMNeT (1289, 1290); a 77.2 m del carril de coches mas cercano

## config.json (copiar a mano estas claves, ver `config_fragmento.json`)
- "Network file": "../escenarios/getafe/getafe.net.xml"
- "Sumocfg file": "../escenarios/getafe/getafe.sumocfg"
- "xmin": 0.0
- "xmax": 1558.9
- "ymin": 0.0
- "ymax": 1529.07
- "UAV Spawn Edge": "28747923"
- "uav_data": solo cambia el primer punto (la base) de cada UAV, ver arriba

## OMNeT++ (`mapa.ini`)
- playgroundSizeX/Y = 2060 m / 2030 m (red + 2 x margen 250)
- Espera de gNodeB: initialX = 2260 m
- numGnb = 6
- Centro del mapa en coordenadas OMNeT++: (1029, 1015)

## Gemelo digital
- El mapa ocupa x = [250, 1809], y = [250, 1779] en coordenadas OMNeT++.
- `AREA_SIZE_X/Y` de los `digital_twin_*.py`: 2060 / 2030 para cubrirlo entero (ahora estan puestos al tamano de Madrid sin margen: 1410 / 1212).

## Validacion en SUMO
- Plugin sin cambios: NO funciona: edges[20] = '-119566041#4' -> Vehicle 'uav_legacy' is not allowed to depart on any lane of edge '-119566041#4'.
- coches_insertados: 514
- coches_en_red_al_final: 9
- coches_parados_>300s_al_final: 0
- maximo_parados_>300s: 0
- pendientes_de_insertar: 0
- colisiones_entre_coches: 0
- Todo correcto
