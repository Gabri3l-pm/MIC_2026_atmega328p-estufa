param(
    [string]$Porta      = "COM3",
    [int]$Baud          = 9600,
    [string]$Registro   = "ensaio_serial.txt",
    [double]$Janela     = 30.0,
    [double]$Tolerancia = 0.2,
    [switch]$ApenasAnalisar
)

$ErrorActionPreference = "Stop"

$inv = [System.Globalization.CultureInfo]::InvariantCulture
$utf8SemBom = [System.Text.UTF8Encoding]::new($false)

function Test-Finito([double]$Valor) {
    return (-not [double]::IsNaN($Valor)) -and (-not [double]::IsInfinity($Valor))
}

function Get-Media([System.Collections.Generic.List[double]]$Valores) {
    if ($Valores.Count -eq 0) { throw "Lista vazia no calculo de media." }
    $soma = 0.0
    foreach ($v in $Valores) { $soma += $v }
    return $soma / $Valores.Count
}

function Read-Ensaio([string]$CaminhoArquivo) {
    $base  = [System.Collections.Generic.List[double[]]]::new()
    $step  = [System.Collections.Generic.List[double[]]]::new()
    $fim   = $null
    $ativo = $false
    $erroEnsaio = $null

    # Abre com FileShare.ReadWrite para poder analisar mesmo com o monitor gravando no log
    $fs = [System.IO.FileStream]::new(
        $CaminhoArquivo,
        [System.IO.FileMode]::Open,
        [System.IO.FileAccess]::Read,
        [System.IO.FileShare]::ReadWrite
    )
    $sr = [System.IO.StreamReader]::new($fs, [System.Text.Encoding]::UTF8)

    try {
        while (($linhaBruta = $sr.ReadLine()) -ne $null) {
            $linha = $linhaBruta.Trim().TrimStart([char]0xFEFF)

            if ($linha -eq "# INICIO ENSAIO") {
                $base.Clear()
                $step.Clear()
                $fim   = $null
                $ativo = $true
                $erroEnsaio = $null
            }
            elseif ($ativo -and (
                $linha.StartsWith("# FIM STEP:") -or
                $linha.StartsWith("# STOP:") -or
                $linha.StartsWith("# ABORTADO:")
            )) {
                $fim   = $linha
                $ativo = $false
            }
            elseif ($ativo -and ($linha.StartsWith("BASE,") -or $linha.StartsWith("STEP,"))) {
                $partes = $linha.Split(",")
                if ($partes.Count -ne 4) {
                    $erroEnsaio = "Linha de amostra malformada: $linha"
                    continue
                }

                $fase = $partes[0]
                [double]$t    = 0
                [double]$temp = 0
                [double]$pwm  = 0

                $okT    = [double]::TryParse($partes[1], [System.Globalization.NumberStyles]::Float, $inv, [ref]$t)
                $okTemp = [double]::TryParse($partes[2], [System.Globalization.NumberStyles]::Float, $inv, [ref]$temp)
                $okPwm  = [double]::TryParse($partes[3], [System.Globalization.NumberStyles]::Float, $inv, [ref]$pwm)

                if (-not ($okT -and $okTemp -and $okPwm -and (Test-Finito $t) -and (Test-Finito $temp) -and (Test-Finito $pwm))) {
                    $erroEnsaio = "Amostra invalida ou nao finita."
                    continue
                }

                if ($t -lt 0 -or $pwm -lt 0 -or $pwm -gt 100 -or $temp -lt 0 -or $temp -gt 150) {
                    $erroEnsaio = "Amostra fora dos limites numericos."
                    continue
                }
                if ($fase -eq "BASE" -and $step.Count -gt 0) {
                    $erroEnsaio = "Amostra BASE recebida depois de STEP."
                    continue
                }
                $reg = [double[]]@($t, $temp, $pwm)
                if ($fase -eq "BASE") { $base.Add($reg) } else { $step.Add($reg) }
            }
        }
    }
    finally {
        $sr.Close()
        $fs.Close()
    }

    if ([string]::IsNullOrEmpty($fim) -or $fim.StartsWith("# ABORTADO:")) {
        throw "Ultimo ensaio incompleto ou abortado; repita o experimento."
    }

    if ($null -ne $erroEnsaio) { throw $erroEnsaio }

    $etapas = @(
        @{ Nome = "BASE"; Dados = $base },
        @{ Nome = "STEP"; Dados = $step }
    )

    foreach ($etapa in $etapas) {
        $nome  = $etapa.Nome
        $dados = $etapa.Dados

        if ($dados.Count -lt 3) {
            throw "Poucos dados de $nome."
        }
        for ($i = 0; $i -lt $dados.Count; $i++) {
            if ([Math]::Abs($dados[$i][0] - ($i * 0.5)) -gt 1e-6) {
                throw "Amostras ausentes, duplicadas ou fora de ordem em $nome."
            }
            if ([Math]::Abs($dados[$i][2] - $dados[0][2]) -gt 1e-6) {
                throw "PWM nao constante em $nome."
            }
        }
    }

    if ($step[0][2] -le $base[0][2]) {
        throw "Degrau de aquecimento invalido."
    }

    return @{ Base = $base; Step = $step }
}

function Get-Patamar([System.Collections.Generic.List[double[]]]$Dados, [double]$JanelaSeg) {
    $fim = $Dados[$Dados.Count - 1][0]
    if ($fim -lt $JanelaSeg) {
        throw ("Etapa mais curta que a janela de estabilidade ({0} s)." -f $JanelaSeg.ToString("G", $inv))
    }

    $v = [System.Collections.Generic.List[double]]::new()
    foreach ($r in $Dados) {
        if ($r[0] -ge ($fim - $JanelaSeg)) {
            $v.Add($r[1])
        }
    }

    $n = [int][Math]::Floor($v.Count / 2)
    if ($n -lt 1) {
        throw "Poucas amostras dentro da janela de estabilidade."
    }

    $mTotal  = Get-Media $v
    $mInicio = Get-Media ($v.GetRange(0, $n))
    $mFim    = Get-Media ($v.GetRange($n, $v.Count - $n))

    return @{
        Media  = $mTotal
        Deriva = [Math]::Abs($mInicio - $mFim)
    }
}

function Get-Estimativa(
    [System.Collections.Generic.List[double[]]]$Base,
    [System.Collections.Generic.List[double[]]]$Step,
    [double]$JanelaSeg = 30.0,
    [double]$Tol = 0.2
) {
    $p0 = Get-Patamar $Base $JanelaSeg
    $pf = Get-Patamar $Step $JanelaSeg

    $t0      = $p0.Media
    $deriva0 = $p0.Deriva
    $tf      = $pf.Media
    $derivaf = $pf.Deriva
    $delta   = $tf - $t0

    $maxDeriva = [Math]::Max($deriva0, [Math]::Max($derivaf, [Math]::Abs($Step[0][1] - $t0)))
    if ($maxDeriva -gt $Tol) {
        throw "Patamar inicial ou final nao estabilizado segundo o criterio escolhido; repita ou revise a janela."
    }
    if ($delta -le [Math]::Max(0.5, 3.0 * $Tol)) {
        throw "Variacao termica muito pequena para estimativa confiavel."
    }

    $du   = $Step[0][2] - $Base[0][2]
    $alvo = $t0 + (1.0 - [Math]::Exp(-1.0)) * $delta

    for ($i = 0; $i -lt ($Step.Count - 1); $i++) {
        $a = $Step[$i]
        $b = $Step[$i + 1]
        if (($a[1] -lt $alvo) -and ($alvo -le $b[1])) {
            $tau = $a[0] + ($alvo - $a[1]) * ($b[0] - $a[0]) / ($b[1] - $a[1])
            return @{
                T0      = $t0
                Tf      = $tf
                Du      = $du
                K       = $delta / $du
                Alvo    = $alvo
                Tau     = $tau
                Deriva0 = $deriva0
                Derivaf = $derivaf
            }
        }
    }

    throw "Cruzamento de 63,2% nao encontrado."
}

function Invoke-AnaliseEnsaio([string]$CaminhoArquivo, [double]$JanelaSeg, [double]$Tol) {
    try {
        $caminhoAbs = [System.IO.Path]::GetFullPath($CaminhoArquivo)
        $ensaio     = Read-Ensaio $caminhoAbs

        $dir   = [System.IO.Path]::GetDirectoryName($caminhoAbs)
        $stem  = [System.IO.Path]::GetFileNameWithoutExtension($caminhoAbs)
        $saida = Join-Path $dir ($stem + "_limpo.csv")

        $sw = [System.IO.StreamWriter]::new($saida, $false, $utf8SemBom)
        try {
            $sw.WriteLine("fase,tempo_s,temperatura_C,pwm_pct")
            foreach ($r in $ensaio.Base) {
                $sw.WriteLine(("BASE,{0},{1},{2}" -f $r[0].ToString("G", $inv), $r[1].ToString("G", $inv), $r[2].ToString("G", $inv)))
            }
            foreach ($r in $ensaio.Step) {
                $sw.WriteLine(("STEP,{0},{1},{2}" -f $r[0].ToString("G", $inv), $r[1].ToString("G", $inv), $r[2].ToString("G", $inv)))
            }
        }
        finally {
            $sw.Close()
        }

        Write-Host ""
        Write-Host "================ ANALISE DO ENSAIO ================" -ForegroundColor Cyan
        Write-Host "CSV limpo: $saida" -ForegroundColor Green

        $res = Get-Estimativa $ensaio.Base $ensaio.Step $JanelaSeg $Tol

        Write-Host ("T0 = {0} C; Tfinal = {1} C; delta PWM = {2} pontos percentuais" -f `
            $res.T0.ToString("F3", $inv), $res.Tf.ToString("F3", $inv), $res.Du.ToString("F3", $inv))
        Write-Host ("K = {0} C/ponto percentual; T63 = {1} C; tau = {2} s" -f `
            $res.K.ToString("F5", $inv), $res.Alvo.ToString("F3", $inv), $res.Tau.ToString("F3", $inv))
        Write-Host ("Modelo aproximado: G(s) = {0}/({1}*s + 1)" -f `
            $res.K.ToString("F5", $inv), $res.Tau.ToString("F3", $inv)) -ForegroundColor Yellow
        Write-Host ("Deriva base/final: {0}/{1} C. Criterio heuristico, confira a curva visualmente." -f `
            $res.Deriva0.ToString("F3", $inv), $res.Derivaf.ToString("F3", $inv))
        Write-Host "Estimativa de primeira ordem sem atraso explicito; inclui efeito do filtro do LM35."
        Write-Host "===================================================" -ForegroundColor Cyan
        return $true
    }
    catch {
        Write-Host ("`nAnalise nao concluida: {0}" -f $_.Exception.Message) -ForegroundColor Red
        return $false
    }
}

# Validacao dos parametros da analise
if (-not (Test-Finito $Janela) -or -not (Test-Finito $Tolerancia) -or ($Janela -lt 1.0) -or ($Tolerancia -le 0.0)) {
    Write-Error "janela >= 1 s e tolerancia positiva e finita"
    exit 1
}

# Modo 1: analisar um arquivo de log ja existente (sem abrir a porta COM)
if ($ApenasAnalisar) {
    $ok = Invoke-AnaliseEnsaio $Registro $Janela $Tolerancia
    if (-not $ok) { exit 1 }
    exit 0
}

# Modo 2: monitor serial ao vivo + gravacao do log + analise automatica/manual
$caminhoLog = [System.IO.Path]::GetFullPath($Registro)
$port = [System.IO.Ports.SerialPort]::new($Porta, $Baud, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$port.ReadBufferSize = 65536
$port.DtrEnable      = $true
$port.NewLine        = "`n"
$port.WriteTimeout   = 1000

$logWriter  = $null
$linhaAtual = ""
$sair       = $false
$digitando  = $false
$cmd        = ""
$ensaioAtivo = $false
$aguardandoParada = $false
$limiteParada = [DateTime]::MinValue
$paradaConfirmada = $false

try {
    # Abre a porta antes de alterar o arquivo; uma falha de conexao nao apaga o registro anterior.
    $port.Open()
    if (Test-Path -LiteralPath $caminhoLog) {
        $backup = $caminhoLog + "." + [DateTime]::Now.ToString("yyyyMMdd_HHmmss_fff") + ".bak"
        Copy-Item -LiteralPath $caminhoLog -Destination $backup
        Write-Host "Registro anterior preservado em: $backup"
    }
    $logWriter = [System.IO.StreamWriter]::new($caminhoLog, $false, $utf8SemBom)
    $logWriter.AutoFlush = $true

    Write-Host "Conectado em $Porta ($Baud bps). Salvando log em: $caminhoLog" -ForegroundColor Cyan
    Write-Host "Atalhos: [C] enviar comando | [A] analisar agora | [Q] parar e sair" -ForegroundColor Cyan
    Write-Host "Use um terminal interativo (Windows PowerShell ou PowerShell)." -ForegroundColor Cyan

    while (-not $sair) {
        if ($port.BytesToRead -gt 0) {
            $trecho = $port.ReadExisting()
            # Processa e grava linhas completas para que a analise leia exatamente o ensaio encerrado.
            $linhaAtual += $trecho
            while ($linhaAtual.Contains("`n")) {
                $idx = $linhaAtual.IndexOf("`n")
                $linha = $linhaAtual.Substring(0, $idx + 1)
                $linhaAtual = $linhaAtual.Substring($idx + 1)
                Write-Host -NoNewline $linha
                $logWriter.Write($linha)
                $completa = $linha.Trim()

                if ($completa -eq "# INICIO ENSAIO") {
                    $ensaioAtivo = $true
                } elseif ($completa.StartsWith("# ABORTADO:")) {
                    $ensaioAtivo = $false
                    Write-Host "Ensaio abortado; verifique a causa antes de repetir." -ForegroundColor Red
                } elseif ($completa.StartsWith("# FIM STEP:") -or $completa.StartsWith("# STOP:")) {
                    $analisar = $ensaioAtivo
                    $ensaioAtivo = $false
                    if ($completa.StartsWith("# STOP:") -and $aguardandoParada) {
                        $paradaConfirmada = $true
                        $sair = $true
                    }
                    if ($analisar) {
                        $logWriter.Flush()
                        [void](Invoke-AnaliseEnsaio $caminhoLog $Janela $Tolerancia)
                    }
                }
            }
        }

        # Leitura de teclado sem Read-Host: a recepcao continua enquanto o comando e digitado.
        if (-not $aguardandoParada -and [Console]::KeyAvailable) {
            $tecla = [Console]::ReadKey($true)
            if ($digitando) {
                switch ($tecla.Key) {
                    'Enter' {
                        Write-Host ""
                        if ($cmd.Trim()) {
                            $port.WriteLine($cmd.Trim())
                            Write-Host "> $($cmd.Trim())" -ForegroundColor Cyan
                        }
                        $cmd = ""
                        $digitando = $false
                    }
                    'Escape' {
                        $cmd = ""
                        $digitando = $false
                        Write-Host "`nComando cancelado."
                    }
                    'Backspace' {
                        if ($cmd.Length -gt 0) { $cmd = $cmd.Substring(0, $cmd.Length - 1); Write-Host -NoNewline "`b `b" }
                    }
                    default {
                        # O buffer de comando do firmware admite ate 19 caracteres.
                        if ($cmd.Length -lt 19 -and $tecla.KeyChar -ge [char]32 -and $tecla.KeyChar -le [char]126) {
                            $cmd += $tecla.KeyChar
                            Write-Host -NoNewline $tecla.KeyChar
                        }
                    }
                }
            } else {
                switch ($tecla.Key) {
                    'C' {
                        $cmd = ""
                        $digitando = $true
                        Write-Host -NoNewline "`nComando (Enter envia; Esc cancela): "
                    }
                    'A' {
                        $logWriter.Flush()
                        [void](Invoke-AnaliseEnsaio $caminhoLog $Janela $Tolerancia)
                    }
                    'Q' {
                        # Solicita a parada antes de fechar a porta, aguardando a confirmacao do firmware.
                        $port.WriteLine("STOP")
                        $aguardandoParada = $true
                        $limiteParada = [DateTime]::UtcNow.AddSeconds(3)
                    }
                }
            }
        }
        if ($aguardandoParada -and [DateTime]::UtcNow -ge $limiteParada) {
            $sair = $true
        }
        Start-Sleep -Milliseconds 30
    }
}
finally {
    # Em caso de erro ou Ctrl+C, a tentativa de STOP nao garante o desligamento fisico.
    if ($port.IsOpen) {
        if (-not $paradaConfirmada) {
            try { $port.WriteLine("STOP") } catch { }
            Write-Warning "Parada nao confirmada. Confira o PWM e desligue o aquecimento na bancada se necessario."
        }
        $port.Close()
    }
    $port.Dispose()
    if ($null -ne $logWriter) {
        if ($linhaAtual.Length -gt 0) { $logWriter.Write($linhaAtual) }
        $logWriter.Close()
    }
    Write-Host "`nPorta $Porta liberada. Log: $caminhoLog" -ForegroundColor Yellow
}
