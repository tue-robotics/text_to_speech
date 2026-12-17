from pathlib import Path

from setuptools import setup

package_name = "text_to_speech"

package_share = Path("share", package_name)

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        (
            Path("share", "ament_index", "resource_index", "packages").as_posix(),
            [Path("resource", package_name).as_posix()],
        ),
        (package_share.as_posix(), ["package.xml"]),
    ],
    scripts=["scripts/google_tts.py", "scripts/play.py", "scripts/player.py", "scripts/text_to_speech_node.py"],
    python_requires=">=3.8",
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Janno Lunenburg",
    maintainer_email="j.j.m.lunenburg@tue.nl",
    description="Text to speech with festival or Philips, and an audio player",
    license="TODO",
    extras_require={"test": ["pytest"]},
)
