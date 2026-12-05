// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;

/** Installs translucent 3D flexing polycarbonate wall, Hub funnel, and backstop net GLBs for AdvantageScope v27. */
public final class YapsFlexFieldAssetInstaller {
  private YapsFlexFieldAssetInstaller() {}

  public static void install() {
    try {
      String appData = System.getenv("APPDATA");
      Path root =
          (appData != null && !appData.isBlank())
              ? Path.of(appData, "AdvantageScope", "userAssets", "Robot_YAPS_FlexField")
              : Path.of(
                  System.getProperty("user.home"),
                  ".config",
                  "AdvantageScope",
                  "userAssets",
                  "Robot_YAPS_FlexField");
      Files.createDirectories(root);
      writeBoxGlb(root.resolve("model.glb"), 0.005f, 0.005f, 0.005f, 0.2f, 0.8f, 1.0f, 0.05f);
      float[][] specs = {
        {0.05f, 4.035f, 1.065f, 0.25f, 0.65f, 1.00f, 0.32f},
        {0.05f, 4.035f, 1.065f, 1.00f, 0.30f, 0.30f, 0.32f},
        {8.270f, 0.05f, 0.255f, 0.60f, 0.90f, 1.00f, 0.28f},
        {8.270f, 0.05f, 0.255f, 0.60f, 0.90f, 1.00f, 0.28f},
        {0.015f, 0.40f, 0.322f, 0.20f, 0.70f, 1.00f, 0.55f},
        {0.015f, 0.40f, 0.322f, 0.20f, 0.70f, 1.00f, 0.55f},
        {0.40f, 0.015f, 0.322f, 0.20f, 0.70f, 1.00f, 0.55f},
        {0.40f, 0.015f, 0.322f, 0.20f, 0.70f, 1.00f, 0.55f},
        {0.012f, 0.62f, 0.520f, 0.95f, 0.95f, 0.95f, 0.40f},
        {0.015f, 0.40f, 0.322f, 1.00f, 0.30f, 0.30f, 0.55f},
        {0.015f, 0.40f, 0.322f, 1.00f, 0.30f, 0.30f, 0.55f},
        {0.40f, 0.015f, 0.322f, 1.00f, 0.30f, 0.30f, 0.55f},
        {0.40f, 0.015f, 0.322f, 1.00f, 0.30f, 0.30f, 0.55f},
        {0.012f, 0.62f, 0.520f, 0.95f, 0.95f, 0.95f, 0.40f},
      };
      StringBuilder comps = new StringBuilder();
      for (int i = 0; i < specs.length; i++) {
        float[] s = specs[i];
        writeBoxGlb(root.resolve("model_" + i + ".glb"), s[0], s[1], s[2], s[3], s[4], s[5], s[6]);
        if (i > 0) comps.append(",");
        String[] zRot = {
          "",
          "",
          "",
          "",
          "{\"axis\":\"y\",\"degrees\":25.8}",
          "{\"axis\":\"y\",\"degrees\":-25.8}",
          "{\"axis\":\"x\",\"degrees\":-25.8}",
          "{\"axis\":\"x\",\"degrees\":25.8}",
          "",
          "{\"axis\":\"y\",\"degrees\":25.8}",
          "{\"axis\":\"y\",\"degrees\":-25.8}",
          "{\"axis\":\"x\",\"degrees\":-25.8}",
          "{\"axis\":\"x\",\"degrees\":25.8}",
          ""
        };
        comps.append("{\"zeroedRotations\":[" + zRot[i] + "],\"zeroedPosition\":[0,0,0]}");
      }
      String cfg =
          "{\"name\":\"YAPS Flex Field\",\"isFTC\":false,\"rotations\":[],\"position\":[0,0,0],\"cameras\":[],\"components\":["
              + comps
              + "]}";
      Files.writeString(root.resolve("config.json"), cfg, StandardCharsets.UTF_8);
      System.out.println("[YAPS] Installed 3D flexing field overlay: " + root);
    } catch (IOException ignored) {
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
            java.util.Locale.ROOT,
            "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],"
                + "\"nodes\":[{\"mesh\":0}],\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":0}]}],"
                + "\"materials\":[{\"doubleSided\":true,\"alphaMode\":\"BLEND\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[%.2f,%.2f,%.2f,%.2f],\"metallicFactor\":0.1,\"roughnessFactor\":0.35}}],"
                + "\"buffers\":[{\"byteLength\":%d}],\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":%d,\"target\":34962},{\"buffer\":0,\"byteOffset\":%d,\"byteLength\":%d,\"target\":34963}],"
                + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":8,\"type\":\"VEC3\",\"min\":[%.4f,%.4f,%.4f],\"max\":[%.4f,%.4f,%.4f]},{\"bufferView\":1,\"componentType\":5123,\"count\":36,\"type\":\"SCALAR\"}]}",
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
    int jLen = ((jb.length + 3) / 4) * 4;
    int total = 12 + 8 + jLen + 8 + binLen;
    ByteBuffer glb = ByteBuffer.allocate(total).order(ByteOrder.LITTLE_ENDIAN);
    glb.putInt(0x46546C67).putInt(2).putInt(total);
    glb.putInt(jLen).putInt(0x4E4F534A).put(jb);
    for (int i = jb.length; i < jLen; i++) glb.put((byte) 0x20);
    glb.putInt(binLen).putInt(0x004E4942).put(bin.array());
    Files.write(out, glb.array());
  }
}
