# Escenario `madrid` (Puerta del Sol)

Copia exacta de los ficheros con los que funcionaba la co-simulacion en
`omnetpp/launch/` (red retocada en netedit, edificios, coches y tipos con
`car_ue`). No se ha regenerado nada.

## Red
- Limites SUMO: x = [179.75, 1589.60], y = [619.12, 1831.07]  (1410 x 1212 m)
- Coches: los de `madrid.rou.xml` original

## UAVs
- Number of UAVs: 3  (Relay Mode: si, total en SUMO: 6)
- `UAV Spawn Edge`: `-334157826#0`, la misma arista que usa hoy el plugin (`edges[20]`)
- Bases (coordenadas SUMO), las de tu config.json:
  - base 0: (1400, 1000)
  - base 1: (1000, 900)
  - base 2: (160, 900)

## config.json (`config_fragmento.json`)
- Igual que ahora salvo `Network file` y `Sumocfg file`, que apuntan a
  `../escenarios/madrid/`, y la clave nueva `UAV Spawn Edge`.
- `xmin/xmax/ymin/ymax` y `uav_data` son los tuyos, sin cambios.

## OMNeT++ (`mapa.ini`)
- Los valores de siempre (playground 1500 x 1300, margen 250, espera de
  gNodeB en x = 1700); solo cambia la ruta de `launchConfig`.

## Validacion en SUMO
- Plugin sin cambios: funciona (edges[20] = '-334157826#0')
- Insercion de los 6 UAVs en la arista: correcta
- Ningun UAV queda pegado a un carril en su base (con y sin coches)
- 3600 s de trafico: 320 coches insertados, 0 atascos, 0 colisiones
- Todo correcto
