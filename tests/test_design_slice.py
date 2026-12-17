"""Offline slice archives must match the audited part, machine and filament."""

import json
from pathlib import Path
from subprocess import CompletedProcess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from zipfile import ZipFile

from tripo_prod.design_slice import verify_plate
from tripo_prod.print_optimizer import slice_with_bambu_studio
from tripo_prod.print_profiles import get_material_profile, get_printer_profile


class SliceTests(unittest.TestCase):
    def test_transient_crash_never_reuses_a_stale_plate(self):
        with TemporaryDirectory() as tmp:
            work = Path(tmp)
            profile = work / "test.json"
            profile.write_text("{}")
            from dataclasses import replace
            printer = replace(get_printer_profile("bambu_x1c"), bambu_machine_json=str(profile),
                              bambu_process_json=str(profile))
            attempts = []

            def fake(cmd, **kwargs):
                name = cmd[cmd.index("--export-3mf") + 1]
                attempts.append(name)
                if len(attempts) <= 2:
                    (Path(kwargs["cwd"]) / name).write_bytes(b"partial")
                    return CompletedProcess(cmd, [3221225477, 3221225480][len(attempts)-1], "", "")
                return CompletedProcess(cmd, 0, "", "")

            with patch("subprocess.run", side_effect=fake), patch(
                    "tripo_prod.print_optimizer.resolve_filament_json_for_printer", return_value=profile):
                result = slice_with_bambu_studio([work / "link.stl"], work / "out.3mf", printer,
                                                 get_material_profile("PLA"), bambu_exe=str(profile))
            self.assertFalse(result["slice_ok"])
            self.assertEqual(result["retry_exit_codes"], [3221225477, 3221225480])
            self.assertEqual(len(set(attempts)), 3)
            self.assertFalse((work / "out.3mf").exists())

    def test_reject_invalid_plate(self):
        printer, material = get_printer_profile("bambu_x1c"), get_material_profile("PLA")
        template = ('<config><plate><metadata key="outside" value="false"/>'
                    '<metadata key="weight" value="2.1"/>'
                    '<object name="front.stl" skipped="false"/></plate></config>')
        with TemporaryDirectory() as temp:
            target = Path(temp) / "front.gcode.3mf"
            for src, dst in [("", ""), ('outside" value="false', 'outside" value="true'),
                             ('skipped="false"', 'skipped="true"'), ("front.stl", "back.stl"),
                             ("2.1", "0"), ("</plate>", '<warning msg="geometry"/></plate>')]:
                with ZipFile(target, "w") as z:
                    z.writestr("Metadata/plate_1.gcode", "; test")
                    z.writestr("Metadata/project_settings.config", json.dumps({
                        "printer_settings_id": Path(printer.bambu_machine_json).stem, "filament_type": ["PLA"]}))
                    z.writestr("Metadata/slice_info.config", template.replace(src, dst))
                if src:
                    with self.assertRaises(ValueError):
                        verify_plate(target, "front.stl", printer, material)
                else:
                    self.assertFalse(verify_plate(target, "front.stl", printer, material)["skipped"])
                    with self.assertRaises(ValueError):
                        verify_plate(target, "front.stl", get_printer_profile("bambu_a1_mini"), material)
                    with self.assertRaises(ValueError):
                        verify_plate(target, "front.stl", printer, get_material_profile("PETG"))
