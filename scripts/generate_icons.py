from pathlib import Path
from PIL import Image, ImageDraw


def render_rover_icon(assets_dir: Path) -> tuple[Path, Path]:
    assets_dir.mkdir(parents=True, exist_ok=True)
    scale = 4
    size = 256 * scale
    img = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    draw = ImageDraw.Draw(img, "RGBA")

    def s(v: float) -> int:
        return int(round(v * scale))

    draw.rounded_rectangle(
        [s(8), s(8), s(248), s(248)],
        radius=s(52),
        fill=(13, 22, 38, 255),
        outline=(30, 64, 104, 255),
        width=s(4),
    )

    for step in range(18):
        t = step / 18.0
        y_top = 84 - t * 64
        half_w = 10 + t * 56
        alpha = int(130 * (1.0 - t * 0.85))
        draw.polygon(
            [
                (s(128), s(84)),
                (s(128 - half_w), s(y_top)),
                (s(128 + half_w), s(y_top)),
            ],
            fill=(6, 182, 212, max(8, alpha // 4)),
        )

    draw.arc([s(70), s(24), s(186), s(86)], start=210, end=330, fill=(34, 211, 238, 210), width=s(3))
    draw.arc([s(88), s(42), s(168), s(92)], start=210, end=330, fill=(16, 185, 129, 225), width=s(3))

    draw.line([(s(72), s(138)), (s(184), s(138))], fill=(100, 116, 139, 255), width=s(6))

    for wx in (44, 184):
        draw.rounded_rectangle(
            [s(wx), s(100), s(wx + 28), s(176)],
            radius=s(10),
            fill=(9, 13, 22, 255),
            outline=(56, 189, 248, 255),
            width=s(3),
        )
        for ty in (115, 130, 145, 160):
            draw.line([(s(wx + 5), s(ty)), (s(wx + 23), s(ty))], fill=(71, 85, 105, 255), width=s(3))

    chassis_pts = [
        (s(88), s(76)),
        (s(168), s(76)),
        (s(180), s(104)),
        (s(176), s(202)),
        (s(154), s(220)),
        (s(102), s(220)),
        (s(80), s(202)),
        (s(76), s(104)),
    ]
    draw.polygon(chassis_pts, fill=(22, 33, 52, 255), outline=(56, 189, 248, 255), width=s(4))

    draw.rounded_rectangle(
        [s(104), s(68), s(152), s(84)],
        radius=s(5),
        fill=(6, 182, 212, 255),
        outline=(224, 242, 254, 255),
        width=s(2),
    )
    draw.ellipse([s(112), s(72), s(120), s(80)], fill=(15, 23, 42, 255))
    draw.ellipse([s(136), s(72), s(144), s(80)], fill=(15, 23, 42, 255))

    arrow_pts = [
        (s(128), s(98)),
        (s(150), s(130)),
        (s(136), s(130)),
        (s(136), s(164)),
        (s(120), s(164)),
        (s(120), s(130)),
        (s(106), s(130)),
    ]
    draw.polygon(arrow_pts, fill=(16, 185, 129, 255))

    draw.ellipse(
        [s(116), s(184), s(140), s(208)],
        fill=(15, 23, 42, 255),
        outline=(148, 163, 184, 255),
        width=s(3),
    )
    draw.ellipse([s(124), s(192), s(132), s(200)], fill=(56, 189, 248, 255))

    final_256 = img.resize((256, 256), Image.Resampling.LANCZOS)
    png_path = assets_dir / "rover_icon.png"
    ico_path = assets_dir / "rover_icon.ico"
    final_256.save(png_path, format="PNG")
    final_256.save(
        ico_path,
        format="ICO",
        sizes=[(16, 16), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)],
    )
    return png_path, ico_path


if __name__ == "__main__":
    project_root = Path(__file__).resolve().parent.parent
    png_out, ico_out = render_rover_icon(project_root / "dashboard" / "assets")
    print(f"Generated {png_out} and {ico_out}")
