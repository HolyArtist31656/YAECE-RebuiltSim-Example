// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;

/** Auto-installs the translucent 18-panel hexagonal Robot_YAPS_FlexField AdvantageScope overlay. */
public final class YapsFlexFieldAssetInstaller {
  private YapsFlexFieldAssetInstaller() {}

  public static void install() {
    try {
      String appData = System.getenv("APPDATA");
      Path base =
          appData != null && !appData.isBlank()
              ? Path.of(appData, "AdvantageScope", "userAssets")
              : Path.of(System.getProperty("user.home"), ".config", "AdvantageScope", "userAssets");
      Path dir = base.resolve("Robot_YAPS_FlexField");
      Files.createDirectories(dir);

      writeBoxGlb(dir.resolve("model.glb"), 0.01f, 0.01f, 0.01f, 0.0f, 0.7f, 1.0f, 0.01f);
      // 0,1: Blue/Red Alliance walls (8.07 m wide x 2.13 m tall)
      writeBoxGlb(dir.resolve("model_0.glb"), 0.05f, 4.035f, 1.065f, 0.10f, 0.75f, 1.0f, 0.34f);
      writeBoxGlb(dir.resolve("model_1.glb"), 0.05f, 4.035f, 1.065f, 1.0f, 0.25f, 0.25f, 0.34f);
      // 2,3: South/North Guardrails (16.54 m long x 0.51 m tall)
      writeBoxGlb(dir.resolve("model_2.glb"), 8.27f, 0.05f, 0.255f, 0.35f, 0.85f, 1.0f, 0.34f);
      writeBoxGlb(dir.resolve("model_3.glb"), 8.27f, 0.05f, 0.255f, 0.35f, 0.85f, 1.0f, 0.34f);

      StringBuilder comps = new StringBuilder();
      for (int i = 0; i < 4; i++) {
        if (i > 0) comps.append(',');
        comps.append("{\"zeroedRotations\":[],\"zeroedPosition\":[0,0,0]}");
      }
      int idx = 4;
      for (int hub = 0; hub < 2; hub++) {
        float cr = hub == 0 ? 0.15f : 1.0f;
        float cg = hub == 0 ? 0.75f : 0.35f;
        float cb = hub == 0 ? 1.0f : 0.20f;
        for (int k = 0; k < 6; k++) {
          writeBoxGlb(
              dir.resolve("model_" + idx + ".glb"), 0.012f, 0.237f, 0.317f, cr, cg, cb, 0.42f);
          double degZ = 30.0 + 60.0 * k;
          comps.append(
              String.format(
                  Locale.ROOT,
                  ",{\"zeroedRotations\":[{\"axis\":\"y\",\"degrees\":24.14},"
                      + "{\"axis\":\"z\",\"degrees\":%.1f}],\"zeroedPosition\":[0,0,0]}",
                  degZ));
          idx++;
        }
        writeBoxGlb(
            dir.resolve("model_" + idx + ".glb"), 0.012f, 0.62f, 0.52f, 0.15f, 0.15f, 0.18f, 0.45f);
        comps.append(",{\"zeroedRotations\":[],\"zeroedPosition\":[0,0,0]}");
        idx++;
      }

      String cfg =
          "{\"name\":\"YAPS Flex Field\","
              + "\"isFTC\":false,"
              + "\"disableSimplification\":true,"
              + "\"rotations\":[],"
              + "\"position\":[0,0,0],"
              + "\"cameras\":[],"
              + "\"components\":["
              + comps
              + "]}";
      Files.writeString(dir.resolve("config.json"), cfg, StandardCharsets.UTF_8);
      System.out.println("[YAPS] Installed 3D flexing field overlay: " + dir);
    } catch (Exception ignored) {
      // Non-fatal in headless CI environments.
    }
  }

  private static void writeBoxGlb(
      Path out, float hx, float hy, float hz, float r, float g, float b, float a)
      throws IOException {
    float[] pos = {
      -hx, -hy, -hz, hx, -hy, -hz, hx, hy, -hz, -hx, hy, -hz,
      -hx, -hy, hz, hx, -hy, hz, hx, hy, hz, -hx, hy, hz
    };
    short[] idx = {
      0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
      2, 3, 7, 2, 7, 6, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5
    };
    int posBytes = pos.length * 4, idxBytes = idx.length * 2;
    int binLen = ((posBytes + idxBytes + 3) / 4) * 4;
    ByteBuffer bin = ByteBuffer.allocate(binLen).order(ByteOrder.LITTLE_ENDIAN);
    for (float v : pos) bin.putFloat(v);
    for (short s : idx) bin.putShort(s);
    String json =
        String.format(
            Locale.ROOT,
            "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],"
                + "\"nodes\":[{\"mesh\":0}],\"meshes\":[{\"primitives\":[{\"attributes\":"
                + "{\"POSITION\":0},\"indices\":1,\"material\":0}]}],\"materials\":[{\"pbrMetallicRoughness\":"
                + "{\"baseColorFactor\":[%.3f,%.3f,%.3f,%.3f],\"metallicFactor\":0.05,\"roughnessFactor\":0.35},"
                + "\"alphaMode\":\"BLEND\",\"doubleSided\":true}],\"buffers\":[{\"byteLength\":%d}],"
                + "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":%d,\"target\":34962},"
                + "{\"buffer\":0,\"byteOffset\":%d,\"byteLength\":%d,\"target\":34963}],"
                + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":8,\"type\":\"VEC3\","
                + "\"min\":[%.4f,%.4f,%.4f],\"max\":[%.4f,%.4f,%.4f]},"
                + "{\"bufferView\":1,\"componentType\":5123,\"count\":36,\"type\":\"SCALAR\"}]}",
            r,
            g,
            b,
            a,
            binLen,
            posBytes,
            posBytes,
            idxBytes,
            -hx,
            -hy,
            -hz,
            hx,
            hy,
            hz);
    byte[] jb = json.getBytes(StandardCharsets.UTF_8);
    int jPad = ((jb.length + 3) / 4) * 4;
    ByteBuffer glb = ByteBuffer.allocate(12 + 8 + jPad + 8 + binLen).order(ByteOrder.LITTLE_ENDIAN);
    glb.putInt(0x46546C67).putInt(2).putInt(glb.capacity());
    glb.putInt(jPad).putInt(0x4E4F534A).put(jb);
    for (int i = jb.length; i < jPad; i++) glb.put((byte) 0x20);
    glb.putInt(binLen).putInt(0x004E4942).put(bin.array());
    Files.write(out, glb.array());
  }
}
