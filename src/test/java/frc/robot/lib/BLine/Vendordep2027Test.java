package frc.robot.lib.BLine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Pattern;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.junit.jupiter.api.Test;

class Vendordep2027Test {
    private static final String BLINE_UUID = "4b7270e9-4e8d-4e7b-8cf0-5805f12c3c7d";
    // The two WPILib vendordeps BLine has an opinion about, read from the manifests
    // WPILib 2027 Alpha 7 ships in its own vendordeps/ directory. Note that WPILib's
    // CommandsV2.json names Commands v3 with a 37-character uuid, one digit longer
    // than the uuid CommandsV3.json actually declares; copying that typo is what made
    // BLine's conflictsWith entry dead for a release.
    private static final String COMMANDS_V2_UUID = "111e20f7-815e-48f8-9dd6-e675ce75b266";
    private static final String COMMANDS_V3_UUID = "4decdc05-a056-46cf-9561-39449bbb0130";
    // GradleRIO 2027.0.0-alpha-7 pins WPIExtension.wpilibYear to this literal and
    // NativeUtils throws InvalidVendorDepYearException on any manifest that disagrees.
    private static final String WPILIB_YEAR = "2027_alpha7";
    private static final Pattern UUID_FORM =
        Pattern.compile("[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}");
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
        assertEquals(WPILIB_YEAR, compatibility.get("wpilibYear"));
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

    @Test
    void everyUuidInTheManifestIsWellFormed() throws Exception {
        JSONObject compatibility = parse("BLine-Lib-2027.json");

        List<String> uuids = new ArrayList<>();
        uuids.add((String) compatibility.get("uuid"));
        for (String section : List.of("requires", "conflictsWith")) {
            for (Object entry : (JSONArray) compatibility.get(section)) {
                uuids.add((String) ((JSONObject) entry).get("uuid"));
            }
        }

        for (String uuid : uuids) {
            assertTrue(
                UUID_FORM.matcher(uuid).matches(),
                uuid + " is not a lowercase 8-4-4-4-12 uuid. WPILib matches these by string "
                    + "equality, so an off-by-one digit silently disables the entry"
            );
        }
    }

    @Test
    void theCommandsV3ConflictNamesTheUuidCommandsV3ActuallyDeclares() throws Exception {
        JSONArray conflicts = (JSONArray) parse("BLine-Lib-2027.json").get("conflictsWith");
        assertEquals(1, conflicts.size());

        JSONObject commandsV3 = (JSONObject) conflicts.getFirst();
        assertEquals(COMMANDS_V3_UUID, commandsV3.get("uuid"));
        assertEquals("CommandsV3.json", commandsV3.get("offlineFileName"));
        assertFalse(
            ((String) commandsV3.get("errorMessage")).isBlank(),
            "WPILib shows this string verbatim and has nothing else to show"
        );
    }

    @Test
    void theManifestRequiresTheCommandsV2Vendordep() throws Exception {
        JSONArray requires = (JSONArray) parse("BLine-Lib-2027.json").get("requires");
        assertEquals(1, requires.size());

        JSONObject commandsV2 = (JSONObject) requires.getFirst();
        assertEquals(COMMANDS_V2_UUID, commandsV2.get("uuid"));
        assertEquals("CommandsV2.json", commandsV2.get("offlineFileName"));
        assertTrue(
            ((String) commandsV2.get("errorMessage")).contains("Commands v2"),
            "NativeUtils prints this message and nothing else when the requirement is unmet"
        );
    }

    @Test
    void theCppHalfDeclaresTheSourcesZipThePublicationActuallyBuilds() throws Exception {
        JSONObject bline =
            (JSONObject) ((JSONArray) parse("BLine-Lib-2027.json").get("cppDependencies")).getFirst();

        // publish.gradle builds both a -headers and a -sources zip; a consumer only
        // receives the sources half if the manifest names its classifier.
        assertEquals("headers", bline.get("headerClassifier"));
        assertEquals("sources", bline.get("sourcesClassifier"));
    }

    private static JSONObject parse(String fileName) throws Exception {
        return (JSONObject) new JSONParser().parse(Files.readString(Path.of(fileName)));
    }
}
