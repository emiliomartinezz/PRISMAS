python3 -c "
import sumolib
net = sumolib.net.readNet('../escenarios/madrid/madrid.net.xml')
print(net.getBoundary())
"
