"""Paginate the same report data without requiring a browser."""

from html import escape
from io import BytesIO
from os.path import relpath
from pathlib import Path
from urllib.parse import quote

from matplotlib import get_data_path
from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle,
)

from .report_data import STATUS_LABEL, pretty_category
from .report_floor_plan import COLORS


def register_fonts():
    directory = Path(get_data_path()) / 'fonts' / 'ttf'
    for name, file in (('AuditText', 'DejaVuSans.ttf'), ('AuditBold', 'DejaVuSans-Bold.ttf')):
        if name not in pdfmetrics.getRegisteredFontNames():
            pdfmetrics.registerFont(TTFont(name, str(directory / file)))
    pdfmetrics.registerFontFamily('AuditText', normal='AuditText', bold='AuditBold',
                                  italic='AuditText', boldItalic='AuditBold')


def fitted_image(source, width, max_height):
    image = Image(source)
    scale = min(width / image.imageWidth, max_height / image.imageHeight)
    image.drawWidth = scale * image.imageWidth
    image.drawHeight = scale * image.imageHeight
    image.hAlign = 'LEFT'
    return image


def page_footer(canvas, doc):
    canvas.setStrokeColor(colors.HexColor('#cbd6e1'))
    canvas.line(doc.leftMargin, 35, A4[0] - doc.rightMargin, 35)
    canvas.setFillColor(colors.HexColor('#4a5d71'))
    canvas.setFont('AuditText', 8)
    canvas.drawString(doc.leftMargin, 23, 'Accessibility audit')
    canvas.drawRightString(A4[0] - doc.rightMargin, 23, f'Page {doc.page}')


def pdf_report(path, destination, data, floor_plan):
    register_fonts()
    body = ParagraphStyle('AuditBody', fontName='AuditText', fontSize=9, leading=13,
                          alignment=TA_LEFT, textColor=colors.HexColor('#17283b'))
    title = ParagraphStyle('AuditTitle', parent=body, fontName='AuditBold', fontSize=24,
                           leading=29, spaceAfter=12, textColor=colors.HexColor('#164a71'))
    heading = ParagraphStyle('AuditHeading', parent=body, fontName='AuditBold', fontSize=15,
                             leading=19, spaceBefore=12, spaceAfter=7, keepWithNext=True)
    caption = ParagraphStyle('AuditCaption', parent=body, fontSize=8, leading=11,
                             textColor=colors.HexColor('#4a5d71'))
    doc = SimpleDocTemplate(str(path), pagesize=A4, title='Accessibility audit',
                            leftMargin=38, rightMargin=38, topMargin=36, bottomMargin=49)

    def label(text, style=body):
        return Paragraph(escape(str(text)), style)

    def table(headers, rows, fractions):
        data_rows = [[Paragraph(f'<b>{escape(str(text))}</b>', body) for text in headers],
                     *[[label(cell) for cell in row] for row in rows]]
        result = Table(data_rows, colWidths=[doc.width * part for part in fractions], repeatRows=1)
        result.setStyle(TableStyle([
            ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#eaf1f8')),
            ('LINEBELOW', (0, 0), (-1, -1), 0.35, colors.HexColor('#cbd6e1')),
            ('VALIGN', (0, 0), (-1, -1), 'TOP'),
            ('TOPPADDING', (0, 0), (-1, -1), 5),
            ('BOTTOMPADDING', (0, 0), (-1, -1), 5),
        ]))
        return result

    story = [
        label('Accessibility audit', title),
        *[Paragraph(f'<b>{escape(key)}</b> · {escape(str(value))}', body)
          for key, value in data['metadata']],
        label('Executive summary', heading),
        table(('Category', *STATUS_LABEL.values()), data['summary'],
              (0.32, 0.12, 0.12, 0.14, 0.14, 0.16)),
        label('Stated measurement uncertainty', heading),
        table(('Module', 'Largest margin by unit', 'Findings with a margin'),
              data['uncertainty'], (0.42, 0.33, 0.25)),
        PageBreak(),
        label('Annotated floor plan', heading),
        fitted_image(str(floor_plan), doc.width, 535),
        label('Pin numbers match the findings below. Leader lines mark the measured locations.', caption),
        PageBreak(),
        label('Findings', heading),
    ]
    if not data['findings']:
        story.append(label('No findings were recorded for this survey.'))
    for row in data['findings']:
        color, status = COLORS[row['pass_fail']], STATUS_LABEL[row['pass_fail']]
        issue = [
            Paragraph(f'<font color="{color}"><b>{row["pin"]} · '
                      f'{escape(pretty_category(row["category"]))} · {status}</b></font>', body),
            label(f'{row["id"]} · {row["coordinates_text"]}'),
            label(f'Measured {row["measured_text"]} · limit {row["limit_text"]}'),
            label(f'Uncertainty margin {row["uncertainty_text"]}', caption),
        ]
        if row.get('reason'):
            issue.append(label(row['reason'], caption))
        if row['evidence']:
            links = ' · '.join(f'<link href="#{asset.key}" color="#115688">'
                               f'{"Camera image" if asset.content else "3D snapshot"}</link>'
                               for asset in row['evidence'])
            issue.append(Paragraph(links, caption))
        story.extend([KeepTogether(issue), Spacer(1, 10)])

    if data['evidence']:
        story.extend([PageBreak(), label('Evidence', heading)])
        for asset in data['evidence']:
            name = escape(asset.path.name)
            anchor = f'<a name="{asset.key}"/>'
            if asset.content:
                story.append(KeepTogether([
                    Paragraph(f'{anchor}<b>{name}</b>', body), Spacer(1, 4),
                    fitted_image(BytesIO(asset.content), doc.width, 330),
                    Spacer(1, 12),
                ]))
            else:
                url = quote(Path(relpath(asset.path, destination)).as_posix(), safe='/')
                story.append(Paragraph(
                    f'{anchor}<link href="{url}" color="#115688">Open 3D snapshot · {name}</link>', body))
    doc.build(story, onFirstPage=page_footer, onLaterPages=page_footer)
