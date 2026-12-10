# Escenario `torredonjimeno`

## Red
- Aristas: 352
- Limites SUMO: x = [0.00, 941.32], y = [0.00, 1235.32]  (941 x 1235 m)
- Coches con ruta: 720 (uno cada 5 s, 30% car_ue)

## UAVs
- Number of UAVs: 3  (Relay Mode: si, total en SUMO: 6)
- Arista de insercion (`UAV Spawn Edge`): `332707690#0`
- Bases (coordenadas SUMO):
  - base 0: (471.2, 621.2)  -> OMNeT (721, 864); a 83.0 m del carril de coches mas cercano
  - base 1: (141.2, 141.2)  -> OMNeT (391, 1344); a 88.2 m del carril de coches mas cercano
  - base 2: (791.2, 141.2)  -> OMNeT (1041, 1344); a 499.8 m del carril de coches mas cercano

## config.json (copiar a mano estas claves, ver `config_fragmento.json`)
- "Network file": "../escenarios/torredonjimeno/torredonjimeno.net.xml"
- "Sumocfg file": "../escenarios/torredonjimeno/torredonjimeno.sumocfg"
- "xmin": 0.0
- "xmax": 941.32
- "ymin": 0.0
- "ymax": 1235.32
- "UAV Spawn Edge": "332707690#0"
- "uav_data": solo cambia el primer punto (la base) de cada UAV, ver arriba

## OMNeT++ (`mapa.ini`)
- playgroundSizeX/Y = 1450 m / 1740 m (red + 2 x margen 250)
- Espera de gNodeB: initialX = 1650 m
- numGnb = 6
- Centro del mapa en coordenadas OMNeT++: (721, 868)

## Gemelo digital
- El mapa ocupa x = [250, 1191], y = [250, 1485] en coordenadas OMNeT++.
- `AREA_SIZE_X/Y` de los `digital_twin_*.py`: 1450 / 1740 para cubrirlo entero (ahora estan puestos al tamano de Madrid sin margen: 1410 / 1212).

## Validacion en SUMO
- Plugin sin cambios: funciona: edges[20] = '-223767469#1' admite el UAV (por casualidad: depende del orden de la red)
- coches_insertados: 720
- coches_en_red_al_final: 13
- coches_parados_>300s_al_final: 0
- maximo_parados_>300s: 0
- pendientes_de_insertar: 0
- colisiones_entre_coches: 0
- Todo correcto
