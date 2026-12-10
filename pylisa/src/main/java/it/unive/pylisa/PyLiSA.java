package it.unive.pylisa;

import it.unive.lisa.LiSA;
import it.unive.lisa.LiSAReport;
import it.unive.lisa.analysis.SimpleAbstractDomain;
import it.unive.lisa.analysis.nonrelational.type.TypeEnvironment;
import it.unive.lisa.analysis.value.ValueDomain;
import it.unive.lisa.conf.LiSAConfiguration;
import it.unive.lisa.interprocedural.ReturnTopPolicy;
import it.unive.lisa.interprocedural.callgraph.RTACallGraph;
import it.unive.lisa.interprocedural.context.ContextBasedAnalysis;
import it.unive.lisa.interprocedural.inlining.InliningAnalysis;
import it.unive.lisa.lattices.heap.allocations.HeapEnvWithFields;
import it.unive.lisa.lattices.types.TypeSet;
import it.unive.lisa.listeners.BottomTopListener;
import it.unive.lisa.listeners.CallResolutionListener;
import it.unive.lisa.outputs.HtmlResults;
import it.unive.lisa.outputs.JSONReportDumper;
import it.unive.lisa.outputs.JSONResults;
import it.unive.lisa.outputs.messages.Message;
import it.unive.lisa.program.Program;
import it.unive.lisa.triage.reachability.ReachabilityVerifier;
import it.unive.lisa.triage.smt.SmtLibProcessSolver;
import it.unive.pylisa.analysis.PyDomain;
import it.unive.pylisa.analysis.constants.PyPentagon;
import it.unive.pylisa.analysis.constants.PyValueDomain;
import it.unive.pylisa.analysis.dataframes.DataframeGraphDomain;
import it.unive.pylisa.analysis.dataframes.DataframeGraphValueDomain;
import it.unive.pylisa.analysis.heap.PyHeap;
import it.unive.pylisa.analysis.types.PyInferredTypes;
import it.unive.pylisa.checks.DataframeDumper;
import it.unive.pylisa.checks.DataframeStructureConstructor;
import it.unive.pylisa.checks.ExceptionChecker;
import it.unive.pylisa.checks.SVCOMPProperty;
import it.unive.pylisa.checks.SVCOMPVerifier;
import it.unive.pylisa.interprocedural.PyEntryStateContextBasedAnalysis;
import it.unive.ros.application.PythonROSNodeBuilder;
import it.unive.ros.application.ROSApplication;
import it.unive.ros.application.RosApplicationBuilder;
import it.unive.ros.application.exceptions.ROSApplicationBuildException;
import it.unive.ros.application.exceptions.ROSNodeBuildException;
import it.unive.ros.models.rclpy.ROSNetwork;
import java.io.IOException;
import java.lang.management.ManagementFactory;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.apache.commons.cli.CommandLine;
import org.apache.commons.cli.CommandLineParser;
import org.apache.commons.cli.DefaultParser;
import org.apache.commons.cli.HelpFormatter;
import org.apache.commons.cli.Option;
import org.apache.commons.cli.Options;
import org.apache.logging.log4j.Level;
import org.apache.logging.log4j.Logger;
import org.graphstream.util.parser.ParseException;

public class PyLiSA {

	private static Logger LOG = org.apache.logging.log4j.LogManager.getLogger(PyLiSA.class);

	// the default bound of the unrollings of a recursive call (see
	// PyEntryStateContextBasedAnalysis)
	private static final int ENTRY_STATE_BOUND = 128;

	// the interprocedural analysis: Inlining, or EntryState[:bound]
	private static String interprocedural = "EntryState";

	/**
	 * The time by which the verification of the warnings must end (as
	 * {@link System#currentTimeMillis()} gives it), when a time limit is given
	 * ({@code --time-limit}), or {@code 0}.
	 */
	private static long verificationDeadline = 0;

	/**
	 * The exceptions that the checker of the properties checks: those of the
	 * properties given with {@code --svcomp-property}, or all of them.
	 */
	private static List<String> checkedExceptions = ExceptionChecker.PROPERTY_EXCEPTIONS;

	/**
	 * The time left, out of the time limit, for writing the results after the
	 * verification of the warnings, in milliseconds: the fraction
	 * {@value #RESULTS_FRACTION} of the limit, at most
	 * {@value #MAX_RESULTS_MILLIS} (as in JLiSA).
	 */
	private static final long MAX_RESULTS_MILLIS = 30_000;

	private static final double RESULTS_FRACTION = 0.1;

	public static void main(
			String[] args)
			throws Exception {
		// Define options
		Options options = new Options();

		Option helpOption = new Option("h", "help", false, "Print this help message");
		Option sourceOption = Option.builder("s")
				.longOpt("source")
				.hasArgs()
				.desc("Source files (e.g. -s file1 file2 file3) - the first input is deemed the main file")
				.required(false) // Will validate manually if help is not used
				.build();

		Option outdirOption = Option.builder("o")
				.longOpt("outdir")
				.hasArg()
				.desc("Output directory")
				.required(false)
				.build();

		Option logLevel = Option.builder("l")
				.longOpt("log-level")
				.hasArg()
				.desc("Log level: (INFO, DEBUG, WARNING, ERROR, FATAL, TRACE, ALL, OFF)")
				.required(false)
				.build();

		Option checker = Option.builder("c")
				.longOpt("checker")
				.hasArg()
				.desc("Checker: (Assert [DEFAULT], checking the properties of the SV-COMP benchmarks)")
				.required(false)
				.build();

		Option numericalDomainOption = Option.builder("n")
				.longOpt("numericalDomain")
				.hasArg()
				.desc("Numerical domain: (ConstantPropagation [the same as ConstantPropagationWithPentagons], ConstantPropagationWithPentagons, ConstantPropagationWithIntervals)")
				.required(false)
				.build();

		Option verifierOption = Option.builder("t")
				.longOpt("verifier")
				.hasArg()
				.desc("Verifier of the warnings: (Reachability [DEFAULT], verifying them through the results of "
						+ "the analysis; Combined, the SV-COMP verifier, falling back to model checking with z3)")
				.required(false)
				.build();

		Option z3Path = Option.builder()
				.longOpt("z3")
				.hasArg()
				.desc("Path to the z3 executable used to verify warnings (by default, z3 is searched in the PATH; without it, warnings that cannot be verified through the results of the analysis stay possible)")
				.required(false)
				.build();

		Option timeLimit = Option.builder()
				.longOpt("time-limit")
				.hasArg()
				.argName("SECONDS")
				.desc("Time limit of the whole run, in seconds: the verification of the warnings ends in time to "
						+ "write the results (warnings not verified by then stay possible). No limit by default")
				.required(false)
				.build();

		Option interproceduralOption = Option.builder("i")
				.longOpt("interprocedural")
				.hasArg()
				.desc("Interprocedural analysis: (EntryState[:bound] [DEFAULT], unrolling recursive calls while their "
						+ "entry state is new, up to bound times [DEFAULT " + ENTRY_STATE_BOUND + "], and solving them "
						+ "with a fixpoint otherwise; Inlining, inlining calls up to a depth of 200)")
				.required(false)
				.build();

		Option svcompProperty = Option.builder()
				.longOpt("svcomp-property")
				.hasArg()
				.desc("SV-COMP property file of the task: only the violations of the property are checked. The "
						+ "option can be repeated. A file that is not the one of a supported property is an error")
				.build();

		Option mode = Option.builder("m")
				.longOpt("mode")
				.hasArg()
				.desc("Execution mode: (Statistics, Debug [DEFAULT], Dataframes, ROS)")
				.required(false)
				.build();

		Option version = Option.builder("v")
				.longOpt("version")
				.desc("Version of the tool")
				.required(false)
				.build();

		Option noHtmlOutput = Option.builder()
				.longOpt("no-html")
				.desc("Disable HTML output (enabled by default)")
				.required(false)
				.build();

		Option dumpExcs = Option.builder("e")
				.longOpt("dump-exceptions")
				.desc("When in statistics mode, log exceptions to standard output")
				.required(false)
				.build();

		Option debugInfo = Option.builder("d")
				.longOpt("debug-information")
				.desc("Produce debug information for the analysis (open calls, bottom states, ...)")
				.required(false)
				.build();

		options.addOption(noHtmlOutput);

		options.addOption(helpOption);
		options.addOption(sourceOption);
		options.addOption(outdirOption);
		options.addOption(logLevel);
		options.addOption(checker);
		options.addOption(numericalDomainOption);
		options.addOption(verifierOption);
		options.addOption(interproceduralOption);
		options.addOption(z3Path);
		options.addOption(timeLimit);
		options.addOption(mode);
		options.addOption(svcompProperty);
		options.addOption(version);
		options.addOption(noHtmlOutput);
		options.addOption(dumpExcs);
		options.addOption(debugInfo);
		// Create parser and formatter
		CommandLineParser parser = new DefaultParser();
		HelpFormatter formatter = new HelpFormatter();
		String[] sources = new String[0];
		String outdir = "";
		String checkerName = "", numericalDomain = "", verifierName = "Reachability", executionMode = "Debug";
		boolean htmlOutput = true;
		boolean dumpExceptions = false;
		boolean debug = false;

		try {
			CommandLine cmd = parser.parse(options, args);

			// Handle help
			if (cmd.hasOption("h") || args.length == 0) {
				formatter.printHelp("pylisa", options, true);
				System.exit(0);
			}

			if (cmd.hasOption("v")) {
				Package pylisaPkg = PyLiSA.class.getPackage();
				String implementationVersion = pylisaPkg.getImplementationVersion();
				System.out.println("PyLiSA version: " + implementationVersion);
				System.exit(0);
			}

			// Check required manually if help was not triggered
			if (!cmd.hasOption("s") || !cmd.hasOption("o")) {
				throw new ParseException("Missing required options: --source and/or --outdir");
			}

			// Check required manually if help was not triggered
			if (!cmd.hasOption("n") || !cmd.hasOption("o")) {
				throw new ParseException("Missing required options: --numericalDomain");
			}
			if (cmd.hasOption("l")) {
				String log4jLevelName = cmd.getOptionValue("l").toUpperCase();
				Level level = Level.getLevel(log4jLevelName);
				if (level == null) {
					throw new ParseException("Invalid log level: " + log4jLevelName);
				}
				LogManager.setLogLevel(level);
			}

			if (cmd.hasOption("no-html")) {
				htmlOutput = false;
			}

			if (cmd.hasOption("e")) {
				dumpExceptions = true;
			}

			if (cmd.hasOption("d")) {
				debug = true;
			}

			checkerName = cmd.getOptionValue("c", "Assert");
			numericalDomain = cmd.getOptionValue("n");
			verifierName = cmd.getOptionValue("t", "Reachability");
			if (!verifierName.equals("Reachability") && !verifierName.equals("Combined"))
				throw new ParseException("Invalid verifier name: " + verifierName);

			if (cmd.hasOption("z3"))
				SmtLibProcessSolver.setZ3Path(cmd.getOptionValue("z3"));

			if (cmd.hasOption("time-limit")) {
				long limit;
				try {
					limit = Long.parseLong(cmd.getOptionValue("time-limit")) * 1000;
				} catch (NumberFormatException e) {
					throw new ParseException("Invalid time limit: " + cmd.getOptionValue("time-limit"));
				}
				if (limit <= 0)
					throw new ParseException("Invalid time limit: " + cmd.getOptionValue("time-limit"));
				// the limit counts from the start of the virtual machine
				long start = ManagementFactory.getRuntimeMXBean().getStartTime();
				verificationDeadline = start + limit
						- Math.min(MAX_RESULTS_MILLIS, (long) (limit * RESULTS_FRACTION));
			}

			checkedExceptions = ExceptionChecker.PROPERTY_EXCEPTIONS;
			if (cmd.hasOption("svcomp-property")) {
				List<String> exceptions = new ArrayList<>();
				for (String propertyFile : cmd.getOptionValues("svcomp-property")) {
					SVCOMPProperty property;
					try {
						property = SVCOMPProperty.read(propertyFile);
					} catch (IOException | RuntimeException e) {
						throw new ParseException(
								"Cannot read the property file " + propertyFile + ": " + e.getMessage());
					}
					if (property == null)
						throw new ParseException("Unsupported property in " + propertyFile);
					for (String exception : property.getExceptions())
						if (!exceptions.contains(exception))
							exceptions.add(exception);
				}
				checkedExceptions = exceptions;
			}

			interprocedural = cmd.getOptionValue("i", "EntryState");
			if (!interprocedural.equals("Inlining") && !interprocedural.matches("EntryState(:[1-9][0-9]*)?"))
				throw new ParseException("Invalid interprocedural analysis: " + interprocedural);

			sources = cmd.getOptionValues("s");
			outdir = cmd.getOptionValue("o");
			if (!outdir.endsWith("/")) {
				outdir += "/";
			}
			// Output
			LOG.info("Source files:");
			for (String file : sources) {
				LOG.info(" - " + file);
			}

			LOG.info("Output directory: " + outdir);

			if (cmd.hasOption("m"))
				executionMode = cmd.getOptionValue("m");

		} catch (ParseException e) {
			LOG.error("Error: " + e.getMessage());
			formatter.printHelp("jlisa", options, true);
			System.exit(1);
		}

		String[] copy = Arrays.copyOfRange(args, 1, args.length);
		switch (executionMode) {
		case "Debug":
			runDebug(sources, outdir, checkerName, numericalDomain, verifierName, htmlOutput, debug);
			break;
		case "Statistics":
			runStatistics(sources, outdir, checkerName, numericalDomain, verifierName, htmlOutput, dumpExceptions,
					debug);
			break;
		case "Dataframes":
			dataframes(copy);
			break;
		case "ROS":
			ros(copy);
			break;
		default:
			LOG.error("Unknown execution mode: " + executionMode);
			System.exit(1);
		}
	}

	private static void ros(
			String[] args)
			throws Exception,
			ROSApplicationBuildException {
		RosApplicationBuilder rob = new RosApplicationBuilder();
		try {
			for (int i = 0; i < args.length - 1; i++) {
				rob.withNode(new PythonROSNodeBuilder(args[i]));
			}
			// rob.withNode(new
			// PythonROSNodeBuilder("ros-tests/lasagna/pasticcio02.py"));
			rob.withWorkDir(args[args.length - 1]);
		} catch (ROSNodeBuildException e) {
			e.printStackTrace();
			throw new Exception(e);
		}

		ROSApplication ra = rob.build();
		System.out.println(ra.getRosNetwork().getNetworkEvents().size());
		ROSNetwork n = ra.getRosNetwork();
		n.processEvents();
		ra.dumpResults();
	}

	private static void dataframes(
			String[] args)
			throws IOException {
		if (args.length < 2) {
			System.err.println("Dataframes mode needs two arguments: the file to analyze and the working directory");
			System.exit(-1);
		}

		String file = args[0];
		String workdir = args[1];
		PyFrontend translator = new PyFrontend();
		Program program = translator.parseFromListOfFile(Arrays.asList(file));

		LiSAConfiguration conf = new LiSAConfiguration();
		conf.workdir = workdir;
		conf.outputs.add(new JSONReportDumper());
		conf.interproceduralAnalysis = new ContextBasedAnalysis<>();
		conf.callGraph = new RTACallGraph();
		conf.openCallPolicy = ReturnTopPolicy.INSTANCE;
		conf.semanticChecks.add(new DataframeDumper());
		conf.semanticChecks.add(new DataframeStructureConstructor());

		conf.analysis = new SimpleAbstractDomain<HeapEnvWithFields, DataframeGraphDomain, TypeEnvironment<TypeSet>>(
				new PyHeap(), new DataframeGraphValueDomain(), new PyInferredTypes());

		LiSA lisa = new LiSA(conf);
		LiSAReport report = lisa.run(program);
		if (!report.getWarnings().isEmpty()) {
			System.out.println("The analysis generated the following warnings:");
			for (Message w : report.getWarnings())
				System.out.println("  " + w);
		}
	}

	private static void runDebug(
			String[] sources,
			String outdir,
			String checkerName,
			String numericalDomain,
			String verifierName,
			boolean htmlOutput,
			boolean debug)
			throws IOException,
			ParseException,
			ParsingException {
		PyFrontend frontend = runFrontend(sources);
		runAnalysis(outdir, checkerName, numericalDomain, verifierName, frontend, htmlOutput, debug);
	}

	private static void runStatistics(
			String[] sources,
			String outdir,
			String checkerName,
			String numericalDomain,
			String verifierName,
			boolean htmlOutput,
			boolean dumpExceptions,
			boolean debug) {
		PyFrontend frontend = null;
		try {
			frontend = runFrontend(sources);
		} catch (Throwable e) {
			Throwable root = e;
			while (root.getCause() != null)
				root = root.getCause();
			CSVExceptionWriter.writeCSV(outdir + "frontend.csv", root);
			LOG.error("Some errors occurred in the frontend outside the parsing phase. Check " + outdir
					+ "/frontend.csv file.");
			if (dumpExceptions)
				root.printStackTrace(System.out);
			System.exit(1);
		}
		try {
			runAnalysis(outdir, checkerName, numericalDomain, verifierName, frontend, htmlOutput, debug);
		} catch (Throwable e) {
			Throwable root = e;
			while (root.getCause() != null)
				root = root.getCause();
			CSVExceptionWriter.writeCSV(outdir + "analysis.csv", root);
			LOG.error("Some errors occurred during the analysis. Check " + outdir + "analysis.csv file.");
			if (dumpExceptions)
				root.printStackTrace(System.out);
			System.exit(1);
		}
	}

	private static PyFrontend runFrontend(
			String[] sources)
			throws IOException,
			ParsingException {
		PyFrontend frontend = null;
		frontend = new PyFrontend();
		frontend.parseFromListOfFile(Arrays.stream(sources).toList());
		return frontend;
	}

	private static void runAnalysis(
			String outdir,
			String checkerName,
			String numericalDomain,
			String verifierName,
			PyFrontend frontend,
			boolean htmlOutput,
			boolean debug)
			throws ParseException {
		Program p = frontend.getProgram();
		LiSAConfiguration conf = new LiSAConfiguration();
		conf.workdir = outdir;
		conf.outputs.add(new JSONResults<>());
		conf.outputs.add(new JSONReportDumper());
		if (interprocedural.startsWith("EntryState"))
			conf.interproceduralAnalysis = new PyEntryStateContextBasedAnalysis<>(interprocedural.contains(":")
					? Integer.parseInt(interprocedural.substring(interprocedural.indexOf(':') + 1))
					: ENTRY_STATE_BOUND);
		else
			conf.interproceduralAnalysis = new InliningAnalysis<>(200, false);
		conf.callGraph = new RTACallGraph();
		conf.openCallPolicy = ReturnTopPolicy.INSTANCE;
		// warnings are verified after the checks
		switch (verifierName) {
		case "Reachability":
			conf.warningVerifier = new ReachabilityVerifier<>();
			break;
		case "Combined":
			// stopping at the first warning that is confirmed for each
			// property
			conf.warningVerifier = new SVCOMPVerifier<>(
					SVCOMPVerifier.firstViolation().withDeadline(verificationDeadline));
			break;
		default:
			throw new ParseException("Invalid verifier name: " + verifierName);
		}
		switch (checkerName) {
		case "Assert":
			// the properties of the SV-COMP benchmarks
			conf.semanticChecks.add(new ExceptionChecker<>(checkedExceptions));
			break;
		case "":
			break;
		default:
			throw new ParseException("Invalid checker name: " + checkerName);
		}
		ValueDomain<?> domain;
		switch (numericalDomain) {
		case "ConstantPropagationWithIntervals":
			// the constant propagation of pylisa, that evaluates the
			// operators of python (e.g. the conversions to int), with the
			// intervals of integers, as in the tests (see TestHelper)
			domain = new PyValueDomain();
			break;
		case "ConstantPropagation":
		case "ConstantPropagationWithPentagons":
			// the same, with the strict upper bounds of pentagons (the default,
			// as the sv-comp wrapper asks for ConstantPropagation)
			domain = new PyPentagon();
			break;
		default:
			throw new ParseException("Invalid numerical domain name: " + numericalDomain);
		}

		conf.analysis = new PyDomain<>(
				new PyHeap(),
				domain,
				new PyInferredTypes());

		if (htmlOutput)
			conf.outputs.add(new HtmlResults<>(true));

		if (debug) {
			conf.asynchronousListeners.add(new BottomTopListener(false));
			conf.asynchronousListeners.add(new CallResolutionListener());
		}

		LiSA lisa = new LiSA(conf);
		lisa.run(p);
	}
}
