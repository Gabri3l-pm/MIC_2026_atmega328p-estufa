param(
    [string]$Porta   = "COM4",
    [int]$Baud       = 500000,
    [double]$Fs      = 120.0, [string]$Arquivo = "dados_120hz.csv"
)

$port = New-Object System.IO.Ports.SerialPort $Porta,$Baud, "None", 8, "One"
$port.ReadBufferSize = 1048576
$port.ReadTimeout    = 500$port.DtrEnable      = $true$port.NewLine        = "`n"

$ms     = New-Object System.IO.MemoryStream
$buffer = New-Object byte[] 65536
$enc    = [System.Text.Encoding]::ASCII
$inv    = [System.Globalization.CultureInfo]::InvariantCulture

$coletando = $false
$parando   = $false
$terminou  = $false
$tail      = ""

try {
    $port.Open()
    Write-Host "Conectado em $Porta ($Baud bps)." -ForegroundColor Cyan
    Write-Host "Aguardando 'PRONTO'... Aperte [I] para iniciar, [P] para parar/salvar ou [Ctrl+C] para cancelar." -ForegroundColor Cyan

    while (-not $terminou) {
        if (-not $coletando) {
            if ($port.BytesToRead -gt 0) {
                Write-Host ($port.ReadExisting()) -NoNewline -ForegroundColor Green
            }

            if ([Console]::KeyAvailable) {
                $tecla = [Console]::ReadKey($true)
                if ($tecla.Key -eq 'I') {
                    $port.DiscardInBuffer()
                    $ms.SetLength(0)
                    $tail = ""
                    $coletando = $true
                    $port.Write("i")
                    Write-Host "`nColeta iniciada (120 Hz)! LED da placa deve acender. Aperte [P] para parar e salvar antes do fim." -ForegroundColor Yellow
                }
            }

            Start-Sleep -Milliseconds 30
        }
        else {
            $disp =$port.BytesToRead
            if ($disp -gt 0) {
                $tam   = [Math]::Min($disp, $buffer.Length)$lidos = $port.Read($buffer, 0, $tam)$ms.Write($buffer, 0,$lidos)

                $trecho = $enc.GetString($buffer, 0, $lidos)$janela = $tail +$trecho
                if ($janela -match "FIM") {
                    $terminou =$true
                }
                if ($janela.Length -gt 10) {$tail = $janela.Substring($janela.Length - 10)
                } else {
                    $tail =$janela
                }
            } else {
                Start