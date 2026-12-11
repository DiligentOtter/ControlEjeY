#!/usr/bin/env python3
"""Arma el PDF de entrega del TFI a partir del informe en Markdown.

Uso (desde la raiz del repo):
    python3 informe/armar_pdf.py --anio 2026
    python3 informe/armar_pdf.py --anio 2026 --borrador   # para revisar, aunque queden marcas

Hace lo siguiente:
  1. Saca del informe las notas internas (linea "Archivo final: ..." y el bloque
     "> Borrador de trabajo ...").
  2. Reemplaza la marca "[Pegar el codigo y capturas de Octave en el PDF.]" del
     Anexo A por el codigo de octave/tfi_eje_y.m y su salida por consola
     (octave/salida_tfi_eje_y.txt). Las capturas de Octave son las figuras 1-13
     del cuerpo del informe (figuras/, generadas con octave/run_all.m).
  3. Convierte a HTML con pandoc (ecuaciones en MathML, imagenes embebidas) y lo
     imprime a PDF A4 con Chrome/Chromium en modo headless.

Nombre de salida: <apellidos>.TFI.SCI<anio>.pdf en la raiz del repo (guia V5).
Si quedan marcas [COMPLETAR], [verificar ...] u otras [Pegar ...], se corta,
salvo con --borrador.

Los diagramas mermaid se dibujan con mermaid.js al imprimir. Por defecto se carga
desde el CDN de jsDelivr (hace falta internet); con --mermaid-js RUTA se usa una
copia local de mermaid.min.js.

Requiere: pandoc >= 2.19 y Chrome o Chromium.
"""
import argparse
import base64
import datetime
import html
import os
import re
import shutil
import subprocess
import sys
import tempfile

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
INFORME = os.path.join(RAIZ, 'informe', 'informe_TFI_Portescap_25GST.md')
CODIGO = os.path.join(RAIZ, 'octave', 'tfi_eje_y.m')
SALIDA = os.path.join(RAIZ, 'octave', 'salida_tfi_eje_y.txt')
ESCUDO = os.path.join(RAIZ, 'figuras', 'escudo_unc.png')
MERMAID_URL = 'https://cdn.jsdelivr.net/npm/mermaid@11/dist/mermaid.min.js'
MARCA_ANEXO = '**[Pegar el código y capturas de Octave en el PDF.]**'

CSS = """
@page { size: A4; margin: 2cm 2cm 2cm 2.5cm; }
body { font-family: "DejaVu Serif", "Times New Roman", serif; font-size: 11pt;
       line-height: 1.4; max-width: none; margin: 0; }
h1 { font-size: 18pt; text-align: center; }
h2 { font-size: 14pt; margin-top: 1.6em; page-break-after: avoid; }
h3 { font-size: 12pt; page-break-after: avoid; }
img { max-width: 100%; display: block; margin: 0.6em auto; page-break-inside: avoid; }
figure { margin: 1em 0; page-break-inside: avoid; }
figcaption { text-align: center; font-size: 9.5pt; font-style: italic; }
table { border-collapse: collapse; margin: 0.8em auto; font-size: 9.5pt; page-break-inside: avoid; }
th, td { border: 1px solid #888; padding: 3px 6px; }
pre { font-size: 8pt; background: #f5f5f5; padding: 6px; white-space: pre-wrap; }
code { font-size: 9pt; }
.mermaid { text-align: center; margin: 1em 0; page-break-inside: avoid; }
.mermaid svg { width: 100%; height: auto; }
.caratula { height: 25cm; text-align: center; font-family: Arial, "Liberation Sans", sans-serif;
             page-break-after: always; display: flex; flex-direction: column; align-items: center; }
.caratula img { width: 3.2cm; margin: 1.5cm auto 0.4cm auto; }
.caratula .unc { font-size: 15pt; font-weight: bold; margin: 0.2em 0; }
.caratula .fac { font-size: 10.5pt; margin: 0.1em 0; }
.caratula .tipo { font-size: 15pt; font-weight: bold; margin-top: 2.2cm; }
.caratula .titulo { font-size: 13pt; margin: 0.6em 2cm 0 2cm; }
.caratula .rotulo { font-size: 11pt; font-weight: bold; margin-top: 1.6cm; margin-bottom: 0.3em; }
.caratula .rotulo + p, .caratula p.dato { font-size: 11pt; margin: 0.1em 0; }
.caratula .fecha { margin-top: auto; font-size: 11pt; }
blockquote { border-left: 3px solid #bbb; margin-left: 0; padding-left: 10px; color: #333; }
"""


def leer(p):
    with open(p, encoding='utf-8') as f:
        return f.read()


def limpiar_notas(md):
    lineas = md.split('\n')
    out, saltando = [], False
    for ln in lineas:
        if ln.startswith('Archivo final:'):
            continue
        if ln.startswith('> Borrador de trabajo'):
            saltando = True
            continue
        if saltando:
            if ln.startswith('>'):
                continue
            saltando = False
        out.append(ln)
    return '\n'.join(out)


def caratula(md, fecha):
    """Saca el encabezado del informe (titulo, alumnos, profesores) y arma la
    caratula con el mismo formato que los TFI aprobados de la catedra."""
    lineas = md.split('\n')
    fin = next(i for i, l in enumerate(lineas) if l.startswith('---') or l.startswith('## '))
    enc = lineas[:fin]
    titulo = next(l[2:].strip() for l in enc if l.startswith('# '))
    alumnos = next(l for l in enc if l.startswith('Alumnos:')).split(':', 1)[1]
    profes = next(l for l in enc if l.startswith('Profesores:')).split(':', 1)[1]

    def personas(txt, dni):
        out = []
        for p in txt.split('–'):
            m = re.match(r'\s*(.+?)\s*\((\d+)\)\s*$', p)
            out.append(f'{m.group(1)} - {m.group(2)}' if (m and dni) else p.strip())
        return ''.join(f'<p class="dato">{html.escape(x)}</p>' for x in out)

    with open(ESCUDO, 'rb') as f:
        escudo = base64.b64encode(f.read()).decode()
    bloque = f"""```{{=html}}
<div class="caratula">
<img src="data:image/png;base64,{escudo}" alt="Escudo UNC">
<p class="unc">UNIVERSIDAD NACIONAL DE CÓRDOBA</p>
<p class="fac">FACULTAD DE CIENCIAS EXACTAS, FÍSICAS Y NATURALES</p>
<p class="fac">CÁTEDRA DE SISTEMAS DE CONTROL I</p>
<p class="tipo">Trabajo Final Integrador</p>
<p class="titulo">"{html.escape(titulo)}"</p>
<p class="rotulo">Alumnos</p>
{personas(alumnos, True)}
<p class="rotulo">Profesores</p>
{personas(profes, False)}
<p class="fecha">{html.escape(fecha)}</p>
</div>
```
"""
    resto = lineas[fin:]
    if resto and resto[0].startswith('---'):
        resto = resto[1:]
    return bloque + '\n'.join(resto)


def ajustar_markdown(md):
    """El informe esta escrito para GitHub; pandoc pide linea en blanco antes de
    una tabla. Se corrige solo en la copia."""
    lineas = md.split('\n')
    out = []
    for i, ln in enumerate(lineas):
        if ln.startswith('|') and out and out[-1].strip() and not out[-1].startswith('|'):
            out.append('')
        out.append(ln)
    return '\n'.join(out)


def mermaid_a_html(md):
    """Los bloques mermaid pasan a <div class="mermaid"> para dibujarlos al imprimir."""
    def reemplazo(m):
        return '```{=html}\n<div class="mermaid">\n' + html.escape(m.group(1)) + '</div>\n```'
    return re.sub(r'```mermaid\n(.*?)```', reemplazo, md, flags=re.S)


def script_mermaid(ruta_js):
    if ruta_js:
        carga = '<script>' + leer(ruta_js).replace('</script', '<\\/script') + '</script>'
    else:
        carga = f'<script src="{MERMAID_URL}"></script>'
    return carga + ('\n<script>mermaid.initialize({startOnLoad: true, theme: "neutral", '
                    'themeVariables: {fontSize: "26px"}, '
                    'flowchart: {useMaxWidth: true, nodeSpacing: 30, rankSpacing: 35}});</script>\n')


def anexo_codigo():
    partes = ['### Código: `octave/tfi_eje_y.m`', '', '```matlab', leer(CODIGO).rstrip(), '```', '']
    if os.path.exists(SALIDA):
        partes += ['### Salida por consola de `tfi_eje_y.m` (Octave)', '', '```', leer(SALIDA).strip('\n'), '```', '']
    return '\n'.join(partes)


def buscar_chrome(opcion):
    if opcion:
        return opcion
    for nombre in ('chromium', 'chromium-browser', 'google-chrome', 'google-chrome-stable', 'chrome'):
        p = shutil.which(nombre)
        if p:
            return p
    for p in ('/opt/pw-browsers/chromium-1243/chrome-linux64/chrome',
              '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
              r'C:\Program Files\Google\Chrome\Application\chrome.exe'):
        if os.path.exists(p):
            return p
    sys.exit('No encontre Chrome/Chromium: pasalo con --chrome RUTA')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--anio', required=True, help='año para el nombre del archivo (SCI<anio>)')
    ap.add_argument('--apellidos', default='SanchezOliveto-Rojas', help='Apellido1-Apellido2')
    ap.add_argument('--fecha', default=datetime.date.today().strftime('%m/%Y').lstrip('0'),
                    help='fecha de la caratula (por defecto mes/año actual, ej. 12/2026)')
    ap.add_argument('--borrador', action='store_true', help='generar aunque queden marcas pendientes')
    ap.add_argument('--chrome', help='ruta a Chrome/Chromium')
    ap.add_argument('--mermaid-js', help='copia local de mermaid.min.js (si no, se usa el CDN)')
    a = ap.parse_args()

    md = limpiar_notas(leer(INFORME))
    if MARCA_ANEXO in md:
        md = md.replace(MARCA_ANEXO, anexo_codigo())

    md = ajustar_markdown(caratula(md, a.fecha))
    hay_mermaid = '```mermaid' in md
    md = mermaid_a_html(md)

    pendientes = [(i + 1, l.strip()) for i, l in enumerate(md.split('\n'))
                  if re.search(r'\[(COMPLETAR|verificar|Pegar|DECIDIR|VALIDAR)', l)]
    if pendientes:
        print('Quedan marcas pendientes en el informe:')
        for n, l in pendientes:
            print(f'  {l[:110]}')
        if not a.borrador:
            sys.exit('Corregilas o usa --borrador para generar igual.')

    salida = os.path.join(RAIZ, f'{a.apellidos}.TFI.SCI{a.anio}.pdf')
    with tempfile.TemporaryDirectory() as tmp:
        md_tmp = os.path.join(RAIZ, 'informe', '.informe_pdf_tmp.md')
        css = os.path.join(tmp, 'estilo.css')
        html = os.path.join(tmp, 'informe.html')
        with open(md_tmp, 'w', encoding='utf-8') as f:
            f.write(md)
        with open(css, 'w', encoding='utf-8') as f:
            f.write(CSS)
        extra = []
        if hay_mermaid:
            inc = os.path.join(tmp, 'mermaid.html')
            with open(inc, 'w', encoding='utf-8') as f:
                f.write(script_mermaid(a.mermaid_js))
            extra = ['--include-after-body', inc]
        try:
            subprocess.run(['pandoc', md_tmp, '-f', 'markdown+lists_without_preceding_blankline', '-t', 'html5', '--standalone',
                            '--mathml', '--embed-resources', '--css', css,
                            '--resource-path', os.path.join(RAIZ, 'informe'),
                            '--metadata', 'pagetitle=TFI Sistemas de Control I', *extra,
                            '-o', html], check=True)
        finally:
            os.remove(md_tmp)
        subprocess.run([buscar_chrome(a.chrome), '--headless', '--no-sandbox', '--disable-gpu',
                        '--no-pdf-header-footer', '--virtual-time-budget=20000',
                        f'--print-to-pdf={salida}', 'file://' + html],
                       check=True, stderr=subprocess.DEVNULL)
    print('PDF generado:', salida)


if __name__ == '__main__':
    main()
