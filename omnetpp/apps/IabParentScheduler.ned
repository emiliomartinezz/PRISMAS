//
// IabParentScheduler.ned - cambios de padre de los MT a horas fijas (pruebas)
//
// schedule: pares "tiempo mt>estacion" separados por espacios, por ejemplo
//     "10s mtB>gnbA 20s mtB>duA"
// A esa hora el MT se engancha a esa estacion (handover forzado, ver
// NRPhyUeIab). Los MT tienen que usar NRPhyUeIab como capa fisica.
//
// En la co-simulacion el padre lo decide el gemelo; este modulo solo sirve
// para probar el mecanismo sin gemelo.
//
package dronestfg.apps;

simple IabParentScheduler
{
    parameters:
        string schedule = default("");
        @display("i=block/timer;is=s");
}
