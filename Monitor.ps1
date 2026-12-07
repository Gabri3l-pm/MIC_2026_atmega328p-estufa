param(
    [string]$Porta = "COM4",
    [int]$Baud = 9600
)

$port = New-Object System.IO.Ports.SerialPort $Porta, $Baud, "None", 8, "One"
$port.DtrEnable = $true
$port.NewLine = "`n"
$port.Open()

Write-Host "Conectado em $Porta ($Baud bps). Aperte [C] para enviar comando ou [Ctrl+C] para sair." -ForegroundColor Cyan

try {
    while ($true) {
        if ($port.BytesToRead -gt 0) {
            Write-Host -NoNewline $port.ReadExisting()
        }
        if ([Console]::KeyAvailable) {
            $tecla = [Console]::ReadKey($true)
            if ($tecla.Key -eq 'C') {
                Write-Host ""
                $cmd = Read-Host "Comando (ex: SET=35.0)"
                if ($cmd) {
                    $port.WriteLine($cmd)
                }
            }
        }
        Start-Sleep -Milliseconds 30
    }
}
finally {
    if ($port.IsOpen) { $port.Close() }
    $port.Dispose()
    Write-Host "`nPorta $Porta liberada." -ForegroundColor Yellow
}