package it.unive.pylisa.checks;

import it.unive.pylisa.libraries.LibrarySpecificationProvider;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The properties of the Python tasks of SV-COMP, each violated if the program
 * terminates raising one of its exceptions (see {@link ExceptionChecker}).
 */
public enum SVCOMPProperty {

	/**
	 * No assertion fails ({@code assertion-safety.prp}).
	 */
	ASSERTION_SAFETY("assertion-safety", LibrarySpecificationProvider.ASSERTION_ERROR),

	/**
	 * No arithmetic error ({@code arithmetic.prp}).
	 */
	ARITHMETIC("arithmetic", LibrarySpecificationProvider.ZERO_DIVISION_ERROR,
			LibrarySpecificationProvider.FLOATING_POINT_ERROR),

	/**
	 * No failing lookup in a data structure ({@code data-lookup.prp}).
	 */
	DATA_LOOKUP("data-lookup", LibrarySpecificationProvider.KEY_ERROR, LibrarySpecificationProvider.INDEX_ERROR),

	/**
	 * No typing error ({@code dynamic-typing.prp}).
	 */
	DYNAMIC_TYPING("dynamic-typing", LibrarySpecificationProvider.TYPE_ERROR,
			LibrarySpecificationProvider.ATTRIBUTE_ERROR);

	/**
	 * A line of a property file: the exception that must not be left uncaught
	 * by the main module.
	 */
	private static final Pattern LINE = Pattern
			.compile("CHECK\\(\\s*init\\(\\s*main\\(\\s*\\)\\s*\\)\\s*,\\s*!\\s*uncaught\\(\\s*(\\w+)\\s*\\)\\s*\\)");

	/**
	 * The name of this property (the name of its property file).
	 */
	private final String name;

	/**
	 * The exceptions violating this property.
	 */
	private final List<String> exceptions;

	private SVCOMPProperty(
			String name,
			String... exceptions) {
		this.name = name;
		this.exceptions = List.of(exceptions);
	}

	/**
	 * Returns the name of this property.
	 *
	 * @return the name
	 */
	public String getName() {
		return name;
	}

	/**
	 * Returns the exceptions violating this property.
	 *
	 * @return the exceptions
	 */
	public List<String> getExceptions() {
		return exceptions;
	}

	/**
	 * Returns the property whose property file has the given text: one line
	 * {@code CHECK( init(main()), ! uncaught(<exception>))} for each exception
	 * of the property, in any order (blank lines and blanks are ignored).
	 *
	 * @param specification the text of a property file
	 *
	 * @return the property, or {@code null} if no property has that text
	 */
	public static SVCOMPProperty of(
			String specification) {
		Set<String> exceptions = new HashSet<>();
		for (String line : specification.split("\\R")) {
			if (line.isBlank())
				continue;
			Matcher matcher = LINE.matcher(line.strip());
			if (!matcher.matches())
				return null;
			exceptions.add(matcher.group(1));
		}
		for (SVCOMPProperty property : values())
			if (exceptions.equals(new HashSet<>(property.exceptions)))
				return property;
		return null;
	}

	/**
	 * Returns the property of the given property file.
	 *
	 * @param propertyFile the property file
	 *
	 * @return the property, or {@code null} if the file is not the one of a
	 *             property
	 *
	 * @throws IOException if the file cannot be read
	 */
	public static SVCOMPProperty read(
			String propertyFile)
			throws IOException {
		return of(Files.readString(Paths.get(propertyFile)));
	}
}
