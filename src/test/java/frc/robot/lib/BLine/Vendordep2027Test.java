package frc.robot.lib.BLine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.junit.jupiter.api.Test;

class Vendordep2027Test {
    private static final String BLINE_UUID = "4b7270e9-4e8d-4e7b-8cf0-5805f12c3c7d";
    private static final String CANDIDATE_VERSION = "0.9.1-wpilib2027.alpha07.01";
    private static final String GROUP_ID = "org.bline";
    private static final String MAVEN_ROOT =
        "https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/maven/";
    private static final List<String> PUBLISHED_PLATFORMS = List.of(
        "windowsx86-64",
        "linuxarm64",
        "linuxx86-64",
        "linuxsystemcore",
        "osxuniversal"
    );

    @Test
    void compatibilityVendordepIdentifiesThe2027LineAndExactCandidateVersion() throws Exception {
        JSONObject stable = parse("BLine-Lib.json");
        JSONObject compatibility = parse("BLine-Lib-2027.json");

        assertEquals("BLine-Lib-2027.json", compatibility.get("fileName"));
        assertEquals(CANDIDATE_VERSION, compatibility.get("version"));
        assertEquals("2027_alpha7", compatibility.get("wpilibYear"));
        assertEquals(BLINE_UUID, compatibility.get("uuid"));
        assertNotEquals(stable.get("jsonUrl"), compatibility.get("jsonUrl"));
        assertEquals(
            "https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/wpilib-2027/BLine-Lib-2027.json",
            compatibility.get("jsonUrl")
        );
    }

    @Test
    void compatibilityVendordepResolvesFromTheMavenBranchRatherThanJitPack() throws Exception {
        JSONArray mavenUrls = (JSONArray) parse("BLine-Lib-2027.json").get("mavenUrls");

        assertEquals(List.of(MAVEN_ROOT), List.copyOf(mavenUrls));
        assertFalse(
            ((List<?>) mavenUrls).stream().anyMatch(url -> url.toString().contains("jitpack")),
            "JitPack cannot publish native zips and is no longer a BLine install path"
        );
    }

    @Test
    void javaDependenciesResolveTheRenamedArtifactAndCommandsV2() throws Exception {
        JSONArray dependencies = (JSONArray) parse("BLine-Lib-2027.json").get("javaDependencies");
        assertEquals(2, dependencies.size());

        JSONObject bline = (JSONObject) dependencies.getFirst();
        assertEquals(GROUP_ID, bline.get("groupId"));
        assertEquals("BLine-Lib-java", bline.get("artifactId"));
        assertEquals(CANDIDATE_VERSION, bline.get("version"));

        JSONObject commandsV2 = (JSONObject) dependencies.get(1);
        assertEquals("org.wpilib.commandsv2", commandsV2.get("groupId"));
        assertEquals("commandsv2-java", commandsV2.get("artifactId"));
        assertEquals("wpilib", commandsV2.get("version"));
    }

    @Test
    void cppDependenciesDeclareTheStaticLibraryForEveryPublishedPlatform() throws Exception {
        JSONArray dependencies = (JSONArray) parse("BLine-Lib-2027.json").get("cppDependencies");
        assertEquals(1, dependencies.size());

        JSONObject bline = (JSONObject) dependencies.getFirst();
        assertEquals(GROUP_ID, bline.get("groupId"));
        assertEquals("BLine-Lib-cpp", bline.get("artifactId"));
        assertEquals(CANDIDATE_VERSION, bline.get("version"));
        assertEquals("BLine", bline.get("libName"));
        assertEquals("headers", bline.get("headerClassifier"));
        assertEquals(Boolean.FALSE, bline.get("sharedLibrary"));
        assertEquals(Boolean.TRUE, bline.get("skipInvalidPlatforms"));

        JSONArray platforms = (JSONArray) bline.get("binaryPlatforms");
        assertEquals(
            PUBLISHED_PLATFORMS.stream().sorted().toList(),
            ((List<?>) platforms).stream().map(Object::toString).sorted().toList(),
            "A release is invalid unless all five platforms built"
        );
    }

    @Test
    void bothHalvesOfTheManifestShipTheSameVersionAndGroup() throws Exception {
        JSONObject compatibility = parse("BLine-Lib-2027.json");
        String manifestVersion = (String) compatibility.get("version");

        JSONArray java = (JSONArray) compatibility.get("javaDependencies");
        JSONArray cpp = (JSONArray) compatibility.get("cppDependencies");

        // JSONArray is a raw ArrayList, so its stream is erased to Object.
        List<JSONObject> blineJava = ((List<?>) java).stream()
            .map(JSONObject.class::cast)
            .filter(dependency -> GROUP_ID.equals(dependency.get("groupId")))
            .toList();
        assertEquals(1, blineJava.size());

        List<JSONObject> blineCpp = ((List<?>) cpp).stream()
            .map(JSONObject.class::cast)
            .toList();
        assertFalse(blineCpp.isEmpty());

        for (JSONObject dependency : blineCpp) {
            assertEquals(GROUP_ID, dependency.get("groupId"));
            assertEquals(manifestVersion, dependency.get("version"));
        }
        for (JSONObject dependency : blineJava) {
            assertEquals(manifestVersion, dependency.get("version"));
        }

        assertTrue(
            ((JSONArray) compatibility.get("jniDependencies")).isEmpty(),
            "BLine ships no JNI, so the driver artifact from vendor-template does not apply"
        );
    }

    private static JSONObject parse(String fileName) throws Exception {
        return (JSONObject) new JSONParser().parse(Files.readString(Path.of(fileName)));
    }
}
